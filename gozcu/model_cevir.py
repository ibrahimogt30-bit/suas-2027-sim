#!/usr/bin/env python3
"""Hazır modelleri ONNX'e çevirir (yalnızca PC'de, bir kez). Çıktı: [1,300,6] = x1,y1,x2,y2,güven,sınıf."""
from pathlib import Path
from safetensors.torch import load_file
from ultralytics import YOLO
M = Path(__file__).resolve().parent / "model"
v = YOLO("yolo26m.yaml")
from ultralytics.nn.tasks import DetectionModel
w = load_file(M / "visdrone26m.safetensors")          # .pt yerine: dosya içinde kod çalıştıramaz
v.model = DetectionModel("yolo26m.yaml", nc=11, verbose=False)
w = {k.removeprefix("model.") if not k.startswith("model.0") and k.startswith("model.model.") else k: x for k, x in w.items()}
eksik = v.model.load_state_dict(w, strict=False)
print("eksik/fazla ağırlık:", eksik)
v.model.names = dict(enumerate("yaya insan bisiklet araba van kamyon ucteker golgelikli otobus motor diger".split()))
c = YOLO(str(M / "yolo26m.pt"))                       # Ultralytics'in resmî COCO ağırlığı
v.model.args = c.model.args; v.model.task = 'detect'
for m, ad in ((v, "insan_visdrone26m"), (c, "genel_coco26m")):
    m.ckpt_path = str(M / f"{ad}.pt"); m.model.pt_path = m.ckpt_path
    y = m.export(format="onnx", imgsz=1280, opset=17, simplify=True, dynamic=False, nms=False)
    Path(y).rename(M / f"{ad}.onnx") if Path(y) != M / f"{ad}.onnx" else None
    print(ad, "->", y)


def hizlandir(yol):
    """FP16'ya çevirir; BGR uint8 [1,1280,1280,3] girişi alıp dönüşümü ekran kartında yapan katmanları öne ekler."""
    import onnx
    from onnx import TensorProto as T, helper as h
    from onnxconverter_common import float16
    m = onnx.load(yol)
    donusum = {n.name for n in m.graph.node if n.op_type == "Cast"}
    m = float16.convert_float_to_float16(m, keep_io_types=False)
    for n in m.graph.node:                                    # modelin kendi float32 dönüşümleri de FP16 olmalı
        if n.name in donusum and n.attribute[0].i == T.FLOAT:
            n.attribute[0].i = T.FLOAT16
    g = m.graph; del g.value_info[:]                          # eski (float32) ara tipler
    gir = g.input[0].name
    g.initializer.extend([h.make_tensor("on_sira", T.INT64, [3], [2, 1, 0]),
                          onnx.numpy_helper.from_array(__import__("numpy").array(1 / 255, "float16"), "on_olcek")])
    on = [h.make_node("Gather", ["bgr", "on_sira"], ["on_rgb"], axis=3),
          h.make_node("Transpose", ["on_rgb"], ["on_chw"], perm=[0, 3, 1, 2]),
          h.make_node("Cast", ["on_chw"], ["on_f16"], to=T.FLOAT16),
          h.make_node("Mul", ["on_f16", "on_olcek"], [gir])]
    dugum = list(g.node); del g.node[:]; g.node.extend(on + dugum)
    del g.input[:]; g.input.append(h.make_tensor_value_info("bgr", T.UINT8, [1, 1280, 1280, 3]))
    cik = g.output[0].name                                    # çıktı C++ için float32
    g.node.append(h.make_node("Cast", [cik], ["kutular"], to=T.FLOAT))
    del g.output[:]; g.output.append(h.make_tensor_value_info("kutular", T.FLOAT, [1, None, 6]))
    onnx.checker.check_model(m); onnx.save(m, yol)


for ad in ("insan_visdrone26m", "genel_coco26m"):
    hizlandir(M / f"{ad}.onnx")
