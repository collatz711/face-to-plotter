# -*- coding: utf-8 -*-
"""
YOLO 전처리 / 디코딩. 노트북 셀 4 를 그대로 옮겼습니다.

이 모듈은 하드웨어를 모릅니다 (순수 함수만). 임계값 등은 config 에서 읽습니다.

주의 — anchor_mask 순서
  yolo-fastest.cfg 기준 첫 번째 [yolo] 블록(coarse grid) = mask 3,4,5
                        두 번째 [yolo] 블록(fine grid)   = mask 0,1,2
  DPU 컴파일 시 레이어 순서가 유지되므로 outputTensors[0]=coarse 로 가정합니다.
  face_detector 가 기동 시 출력 shape 을 찍어주니, grid 가 큰 쪽이 [0] 으로
  나오면 ANCHOR_MASK 순서를 뒤집으세요.
"""

import cv2
import numpy as np

import config as C

ANCHOR_MASK = [[3, 4, 5], [0, 1, 2]]


def get_class(classes_path):
    with open(classes_path) as f:
        return [c.strip() for c in f.readlines() if c.strip()]


def letterbox_image(image, size):
    """비율을 유지하며 회색(128) 패딩으로 리사이즈."""
    ih, iw, _ = image.shape
    w, h = size
    scale = min(w / iw, h / ih)
    nw, nh = int(iw * scale), int(ih * scale)
    image = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    new_image = np.ones((h, w, 3), np.uint8) * 128
    h_start, w_start = (h - nh) // 2, (w - nw) // 2
    new_image[h_start:h_start + nh, w_start:w_start + nw, :] = image
    return new_image


def pre_process(image, model_image_size):
    image = image[..., ::-1]                       # BGR -> RGB
    image_h, image_w, _ = image.shape
    if model_image_size != (None, None):
        assert model_image_size[0] % 32 == 0, "Multiples of 32 required"
        assert model_image_size[1] % 32 == 0, "Multiples of 32 required"
        boxed_image = letterbox_image(image, tuple(reversed(model_image_size)))
    else:
        new_size = (image_w - (image_w % 32), image_h - (image_h % 32))
        boxed_image = letterbox_image(image, new_size)
    image_data = np.array(boxed_image, dtype="float32") / 255.
    return np.expand_dims(image_data, 0)


def _sigmoid(x):
    return 1 / (1 + np.exp(-x))


def _get_feats(feats, anchors, num_classes, input_shape):
    num_anchors = len(anchors)
    anchors_tensor = np.reshape(np.array(anchors, dtype=np.float32),
                                [1, 1, 1, num_anchors, 2])
    grid_size = np.shape(feats)[1:3]
    nu = num_classes + 5
    predictions = np.reshape(feats, [-1, grid_size[0], grid_size[1],
                                     num_anchors, nu])

    grid_y = np.tile(np.reshape(np.arange(grid_size[0]), [-1, 1, 1, 1]),
                     [1, grid_size[1], 1, 1])
    grid_x = np.tile(np.reshape(np.arange(grid_size[1]), [1, -1, 1, 1]),
                     [grid_size[0], 1, 1, 1])
    grid = np.array(np.concatenate([grid_x, grid_y], axis=-1), dtype=np.float32)

    box_xy = (_sigmoid(predictions[..., :2]) + grid) / \
        np.array(grid_size[::-1], dtype=np.float32)
    box_wh = np.exp(predictions[..., 2:4]) * anchors_tensor / \
        np.array(input_shape[::-1], dtype=np.float32)
    box_confidence = _sigmoid(predictions[..., 4:5])
    box_class_probs = _sigmoid(predictions[..., 5:])
    return box_xy, box_wh, box_confidence, box_class_probs


def correct_boxes(box_xy, box_wh, input_shape, image_shape):
    """letterbox 패딩을 걷어내고 원본 이미지 좌표로 복원."""
    box_yx = box_xy[..., ::-1]
    box_hw = box_wh[..., ::-1]
    input_shape = np.array(input_shape, dtype=np.float32)
    image_shape = np.array(image_shape, dtype=np.float32)
    new_shape = np.around(image_shape * np.min(input_shape / image_shape))
    offset = (input_shape - new_shape) / 2. / input_shape
    scale = input_shape / new_shape

    box_yx = (box_yx - offset) * scale
    box_hw *= scale

    box_mins = box_yx - (box_hw / 2.)
    box_maxes = box_yx + (box_hw / 2.)
    boxes = np.concatenate([box_mins[..., 0:1], box_mins[..., 1:2],
                            box_maxes[..., 0:1], box_maxes[..., 1:2]], axis=-1)
    boxes *= np.concatenate([image_shape, image_shape], axis=-1)
    return boxes


def boxes_and_scores(feats, anchors, classes_num, input_shape, image_shape):
    box_xy, box_wh, conf, cls_probs = _get_feats(
        feats, anchors, classes_num, input_shape)
    boxes = np.reshape(correct_boxes(box_xy, box_wh, input_shape, image_shape),
                       [-1, 4])
    box_scores = np.reshape(conf * cls_probs, [-1, classes_num])
    return boxes, box_scores


def nms_boxes(boxes, scores, thresh=None):
    thresh = C.NMS_THRESH if thresh is None else thresh
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1 + 1) * (y2 - y1 + 1)
    order = scores.argsort()[::-1]

    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1 + 1) * np.maximum(0.0, yy2 - yy1 + 1)
        ovr = inter / (areas[i] + areas[order[1:]] - inter)
        order = order[np.where(ovr <= thresh)[0] + 1]
    return keep


def evaluate(yolo_outputs, image_shape, class_names, anchors, max_boxes=None):
    """DPU 출력 -> (boxes[y1,x1,y2,x2], scores, classes)."""
    max_boxes = C.MAX_BOXES if max_boxes is None else max_boxes
    input_shape = np.shape(yolo_outputs[0])[1:3] * np.array([32, 32])

    boxes, box_scores = [], []
    for i in range(len(yolo_outputs)):
        b, s = boxes_and_scores(yolo_outputs[i], anchors[ANCHOR_MASK[i]],
                                len(class_names), input_shape, image_shape)
        boxes.append(b)
        box_scores.append(s)
    boxes = np.concatenate(boxes, axis=0)
    box_scores = np.concatenate(box_scores, axis=0)

    mask = box_scores >= C.SCORE_THRESH
    boxes_, scores_, classes_ = [], [], []
    for c in range(len(class_names)):
        cb = boxes[mask[:, c]]
        cs = box_scores[:, c][mask[:, c]]
        idx = nms_boxes(cb, cs)[:max_boxes]
        boxes_.append(cb[idx])
        scores_.append(cs[idx])
        classes_.append(np.ones_like(cs[idx], dtype=np.int32) * c)

    return (np.concatenate(boxes_, axis=0),
            np.concatenate(scores_, axis=0),
            np.concatenate(classes_, axis=0))
