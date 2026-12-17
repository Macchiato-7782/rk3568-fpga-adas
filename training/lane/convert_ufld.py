from rknn.api import RKNN
import sys

onnx_path = sys.argv[1]
out_path = sys.argv[2]
dataset_txt = sys.argv[3]

rknn = RKNN(verbose=True)
print("config ret:", rknn.config(mean_values=[[123.675, 116.28, 103.53]],
                                 std_values=[[58.395, 57.12, 57.375]],
                                 quant_img_RGB2BGR=True,
                                 target_platform="rk3568"))
print("load ret:", rknn.load_onnx(model=onnx_path))
print("build ret:", rknn.build(do_quantization=True, dataset=dataset_txt))
print("export ret:", rknn.export_rknn(out_path))
rknn.release()
print("ALL DONE")
