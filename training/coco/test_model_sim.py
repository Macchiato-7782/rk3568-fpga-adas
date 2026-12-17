import sys
import cv2
import numpy as np
from rknn.api import RKNN

IMG_SIZE = (640, 640)
OBJ_THRESH = 0.25
NMS_THRESH = 0.45

CLASSES = ("person","bicycle","car","motorbike","aeroplane","bus","train","truck","boat","traffic light",
           "fire hydrant","stop sign","parking meter","bench","bird","cat","dog","horse","sheep","cow","elephant",
           "bear","zebra","giraffe","backpack","umbrella","handbag","tie","suitcase","frisbee","skis","snowboard",
           "sports ball","kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket","bottle",
           "wine glass","cup","fork","knife","spoon","bowl","banana","apple","sandwich","orange","broccoli",
           "carrot","hot dog","pizza","donut","cake","chair","sofa","pottedplant","bed","diningtable","toilet",
           "tvmonitor","laptop","mouse","remote","keyboard","cell phone","microwave","oven","toaster","sink",
           "refrigerator","book","clock","vase","scissors","teddy bear","hair drier","toothbrush")


def dfl_np(position):
    n, c, h, w = position.shape
    p_num = 4
    mc = c // p_num
    y = position.reshape(n, p_num, mc, h, w)
    y = np.exp(y - y.max(axis=2, keepdims=True))
    y = y / y.sum(axis=2, keepdims=True)
    acc = np.arange(mc, dtype=np.float32).reshape(1, 1, mc, 1, 1)
    return (y * acc).sum(2)


def box_process(position):
    grid_h, grid_w = position.shape[2:4]
    col, row = np.meshgrid(np.arange(grid_w), np.arange(grid_h))
    col = col.reshape(1, 1, grid_h, grid_w)
    row = row.reshape(1, 1, grid_h, grid_w)
    grid = np.concatenate((col, row), axis=1)
    stride = np.array([IMG_SIZE[1] // grid_h, IMG_SIZE[0] // grid_w]).reshape(1, 2, 1, 1)
    position = dfl_np(position)
    box_xy = grid + 0.5 - position[:, 0:2, :, :]
    box_xy2 = grid + 0.5 + position[:, 2:4, :, :]
    xyxy = np.concatenate((box_xy * stride, box_xy2 * stride), axis=1)
    return xyxy


def post_process(input_data):
    boxes, scores, classes_conf = [], [], []
    pair_per_branch = len(input_data) // 3
    for i in range(3):
        boxes.append(box_process(input_data[pair_per_branch * i]))
        classes_conf.append(input_data[pair_per_branch * i + 1])
        scores.append(np.ones_like(input_data[pair_per_branch * i + 1][:, :1, :, :], dtype=np.float32))

    def sp_flatten(_in):
        ch = _in.shape[1]
        _in = _in.transpose(0, 2, 3, 1)
        return _in.reshape(-1, ch)

    boxes = [sp_flatten(v) for v in boxes]
    classes_conf = [sp_flatten(v) for v in classes_conf]
    scores = [sp_flatten(v) for v in scores]

    boxes = np.concatenate(boxes)
    classes_conf = np.concatenate(classes_conf)
    scores = np.concatenate(scores)

    class_max_score = np.max(classes_conf, axis=-1)
    classes = np.argmax(classes_conf, axis=-1)
    pos = np.where(class_max_score * scores.reshape(-1) >= OBJ_THRESH)
    boxes = boxes[pos]
    classes = classes[pos]
    sc = (class_max_score * scores.reshape(-1))[pos]

    keep = []
    for c in set(classes.tolist()):
        inds = np.where(classes == c)[0]
        b = boxes[inds]
        s = sc[inds]
        order = s.argsort()[::-1]
        while order.size > 0:
            i = order[0]
            keep.append(inds[i])
            xx1 = np.maximum(b[i, 0], b[order[1:], 0])
            yy1 = np.maximum(b[i, 1], b[order[1:], 1])
            xx2 = np.minimum(b[i, 2], b[order[1:], 2])
            yy2 = np.minimum(b[i, 3], b[order[1:], 3])
            w1 = np.maximum(0.0, xx2 - xx1)
            h1 = np.maximum(0.0, yy2 - yy1)
            inter = w1 * h1
            areas = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
            ovr = inter / (areas[i] + areas[order[1:]] - inter)
            inds2 = np.where(ovr <= NMS_THRESH)[0]
            order = order[inds2 + 1]
    if not keep:
        return None, None, None
    return boxes[keep], classes[keep], sc[keep]


def main():
    onnx_path = sys.argv[1]
    img_path = sys.argv[2]
    dataset_txt = sys.argv[3]

    rknn = RKNN(verbose=False)
    print("config ret=", rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform="rk3568"))
    print("load_onnx ret=", rknn.load_onnx(model=onnx_path))
    print("build ret=", rknn.build(do_quantization=True, dataset=dataset_txt))
    print("init_runtime ret=", rknn.init_runtime())

    img_src = cv2.imread(img_path)
    h, w = img_src.shape[:2]
    r = min(IMG_SIZE[0] / w, IMG_SIZE[1] / h)
    nw, nh = int(round(w * r)), int(round(h * r))
    pad_w = (IMG_SIZE[0] - nw) // 2
    pad_h = (IMG_SIZE[1] - nh) // 2
    resized = cv2.resize(img_src, (nw, nh))
    canvas = np.zeros((IMG_SIZE[1], IMG_SIZE[0], 3), dtype=np.uint8)
    canvas[pad_h:pad_h + nh, pad_w:pad_w + nw] = resized
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)

    outputs = rknn.inference(inputs=[rgb], data_format="nhwc")
    print("num outputs:", len(outputs), [tuple(o.shape) for o in outputs])
    boxes, classes, scores = post_process(outputs)

    print("== detections ==")
    if boxes is None:
        print("NONE")
    else:
        for b, c, s in zip(boxes, classes, scores):
            x1 = int(max(0, b[0] - pad_w) / r)
            y1 = int(max(0, b[1] - pad_h) / r)
            x2 = int(min(IMG_SIZE[0], b[2] - pad_w) / r)
            y2 = int(min(IMG_SIZE[1], b[3] - pad_h) / r)
            print("%s @ (%d %d %d %d) %.3f" % (CLASSES[int(c)], x1, y1, x2, y2, s))
    rknn.release()


if __name__ == "__main__":
    main()
