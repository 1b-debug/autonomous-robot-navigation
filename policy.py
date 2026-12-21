"""运行时只有定位分散程度和激光数据年龄，禁止读取评测目录。"""
import math

MODES=('fixed','slow','matched','speed','inflate','adaptive')

def limits(mode,spread,age):
    if mode not in MODES:
        raise ValueError(mode)
    # 用分档与死区避免参数服务每帧更新。分散程度不是碰撞概率。
    level=max(0,min(2,int(spread>=.30)+int(spread>=.45)))
    if age>.22:
        level=max(1,level)
    if age>.40:
        level=2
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
