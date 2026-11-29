# -*- coding: utf-8 -*-
"""token 花在哪：拆 system / tools / 各类消息"""
import glob, json, collections

SID = "local-cd002bb562baa513f7d339369583f0d9820724720c473f505f3d027abf91c17d"
fs = sorted(glob.glob(rf"D:\Hermes\sessions\request_dump_{SID}_*.json"))

def body_of(f):
    d = json.load(open(f, encoding="utf-8"))
    b = d["request"]["body"]
    if isinstance(b, str):
        b = json.loads(b)
    return b

def walk(msg):
    out = []
    c = msg.get("content")
    role = msg.get("role", "?")
    if isinstance(c, str):
        out.append((f"{role}:文本", len(c)))
    elif isinstance(c, list):
        for blk in c:
            if not isinstance(blk, dict):
                continue
            t = blk.get("type")
            if t == "text":
                out.append((f"{role}:文本", len(blk.get("text", ""))))
            elif t in ("image", "image_url"):
                out.append(("★图片", 0))
            elif t == "tool_result":
                inner = blk.get("content")
                s = inner if isinstance(inner, str) else json.dumps(inner, ensure_ascii=False)
                out.append(("工具返回", len(s)))
            elif t in ("tool_use", "tool_call"):
                out.append(("工具调用", len(json.dumps(blk.get("input", blk), ensure_ascii=False))))
            else:
                out.append((f"{role}:{t}", len(json.dumps(blk, ensure_ascii=False))))
    return out

print(f"{'时间':<12}{'msgs':>6}{'总字符':>10}{'≈token':>9}{'图片':>6}")
last = None
for f in fs:
    b = body_of(f)
    msgs = b.get("messages", [])
    agg = collections.Counter()
    imgs = 0
    for m in msgs:
        for k, n in walk(m):
            if k == "★图片":
                imgs += 1
            else:
                agg[k] += n
    tot = sum(agg.values())
    print(f"{f[-22:-5]:<12}{len(msgs):>6}{tot:>10,}{tot//3:>9,}{imgs:>6}")
    last = (b, agg, tot, imgs)

b, agg, tot, imgs = last
tools_chars = len(json.dumps(b.get("tools", []), ensure_ascii=False))
print(f"\n=== 峰值请求构成（总 {tot:,} 字符 ≈ {tot//3:,} token，含 {imgs} 张图）===")
print(f"{'工具 schema':<18}{tools_chars:>9,} 字符  {tools_chars//3:>7,} token")
base = tot + tools_chars
for k, n in agg.most_common(10):
    print(f"{k:<18}{n:>9,} 字符  {n//3:>7,} token  {n/base*100:>5.1f}%")

allm = []
for i, m in enumerate(b.get("messages", [])):
    w = walk(m)
    n = sum(x[1] for x in w)
    img = any(k == "★图片" for k, _ in w)
    allm.append((n, i, m.get("role"), img))
allm.sort(reverse=True)
print("\n=== 单条最大的 6 条 ===")
for n, i, role, img in allm[:6]:
    print(f"  #{i:<4} {role:<9}{'[含图]' if img else '      '}{n:>9,} 字符")
