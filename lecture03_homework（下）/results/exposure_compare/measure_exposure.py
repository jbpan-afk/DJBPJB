import cv2, numpy as np

def measure(path):
    img = cv2.imread(path)
    if img is None:
        print("读不到:", path); return
    B, G, R = cv2.split(img)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    bg_mean = float(gray.mean())
    mask = ((R.astype(int) - B.astype(int) > 40) & (R > 60)).astype(np.uint8)
    n = int(mask.sum())
    if n == 0:
        print(f"{path}: 未检测到红灯条像素"); return
    lamp_gray = gray[mask == 1]
    r_lamp = R[mask == 1]
    print(f"--- {path}")
    print(f"  全图平均灰度(背景)      : {bg_mean:.1f}")
    print(f"  红灯条像素数           : {n}")
    print(f"  红灯条灰度中位数       : {float(np.median(lamp_gray)):.1f}")
    print(f"  红灯条灰度最大值       : {float(lamp_gray.max()):.1f}")
    print(f"  红灯条R通道中位数/最大 : {float(np.median(r_lamp)):.1f} / {float(r_lamp.max()):.1f}")

for p in ["results/exposure_compare/exp_short.png",
          "results/exposure_compare/exp_mid.png",
          "results/exposure_compare/exp_long.png"]:
    measure(p)
