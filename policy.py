"""运行时只有定位分散程度和激光数据年龄，禁止读取评测目录。"""
import math

MODES=('fixed','slow','matched','speed','inflate','adaptive')

def triggers(spread,age):
    """分散度门槛对应 5 cm 栅格的 0.6 格、1 格，延迟另行标记。"""
    if not math.isfinite(spread) or not math.isfinite(age):
        return 2,2
    return int(spread>=.030)+int(spread>=.050),int(age>.22)+int(age>.40)

def limits(mode,spread,age):
    if mode not in MODES:
        raise ValueError(mode)
    level=max(triggers(spread,age))
    cap={'slow':.24,'matched':.34}.get(mode,.44)
    radius=.70
    if mode in ('adaptive','speed'):
        cap=(.44,.34,.24)[level]
    if mode in ('adaptive','inflate'):
        radius=(.70,.80,.90)[level]
    return cap,radius

def bounded(v,w,cap):
    if not all(map(math.isfinite,(v,w,cap))):
        return 0.,0.
    return min(cap,max(-min(.35,cap),v)),min(1.9,max(-1.9,w))
