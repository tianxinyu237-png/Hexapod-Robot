# -*- coding: utf-8 -*-
"""统计 token 花在哪：按消息类别聚合 request_dump"""
import glob, json, os, collections

files = sorted(glob.glob(r"D:\Hermes\sessions\request_dump_local-*.json"))
print(f"共 {len(files)} 次请求转储\n")

def parts(msg):
    """返回 [(类别, 字符数)]"""
    out = []
    c = msg.get("content")
    if isinstance(c, str):
        out.append((msg.get("role", "?"), len(c)))
    elif isinstance(c, list):
        for blk in c:
            t = blk.get("type") if isinstance(blk, dict) else None
            if t == "text":
                out.append((msg.get("role", "?") + ":text", len(blk.get("text", ""))))
            elif t in ("image", "image_url"):
                out.append(("IMAGE", 0))
            elif t == "tool_result":
                inner = blk.get("content")
                n = len(json.dumps(inner, ensure_ascii=False)) if not isinstance(inner, str) else len(inner)
                out.append(("tool_result", n))
            else:
                out.append((str(t), len(json.dumps(blk, ensure_ascii=False))))
    return out

rows = []
for f in files[-8:]:
    try:
        d = json.load(open(f, encoding="utf-8"))
    except Exception:
        continue
    body = d.get("request") or d.get("body") or d
    msgs = body.get("messages") or []
    agg = collections.Counter()
    imgs = 0
    for m in msgs:
        for k, n in parts(m):
            if k == "IMAGE":
                imgs += 1
            else:
                agg[k] += n
    total = sum(agg.values())
    rows.append((os.path.basename(f)[-19:], total, imgs, agg))

print(f"{'时间':<20}{'字符':>10}{'≈token':>9}{'图片':>6}")
for ts, total, imgs, agg in rows:
    print(f"{ts:<20}{total:>10,}{total//3:>9,}{imgs:>6}")

if rows:
    ts, total, imgs, agg = rows[-1]
    print("\n=== 最后一次请求的构成（前 8）===")
    for k, n in agg.most_common(8):
        print(f"{k:<24}{n:>9,} 字符   {n//3:>7,} token   {n/max(total,1)*100:>5.1f}%")
