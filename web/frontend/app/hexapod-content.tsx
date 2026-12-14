"use client";

import type { FootPt } from "@/lib/hexapod-scene";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { SceneAPI } from "@/lib/hexapod-scene";

/** 腿号必须和固件 leg_gait.c 的 leg_cfg[6] 一致，否则「拖右前动左前」根本对不上：
 *    leg_cfg[0] 前左、[1] 中左、[2] 后左、[3] 前右、[4] 中右、[5] 后右
 *    （id = leg*3 + joint -> id0~2 前左、id3~5 中左 ... id15~17 后右） */
const LEGS = [
  { idx: 0, name: "左前" },
  { idx: 1, name: "左中" },
  { idx: 2, name: "左后" },
  { idx: 3, name: "右前" },
  { idx: 4, name: "右中" },
  { idx: 5, name: "右后" },
];
const JOINTS = ["coxa", "femur", "tibia"] as const;
const JOINT_CN = ["髋", "大腿", "小腿"];
const LEG_CN = ["腿1", "腿2", "腿3", "腿4", "腿5", "腿6"];

/** bridge 的 WebSocket 端口。
 *  ★ M3：bridge 现在会做端口自愈 —— 8765 被别的程序占了就自动顺延到 8766、8767…
 *    所以这里不能写死，要按顺序试。连上第一个就锁定，之后断线只连那个。 */
const WS_PORT_START = 8765;
const WS_PORT_COUNT = 10;

/* ══ 真机站立位：每条腿一套舵机角（0~270，deg） ══
 * 2026-11-28 逐腿截图实测。六条腿的髋零位差 240°、大腿差 100°，
 * 因为六个髋舵盘和腿2/腿5 的大腿舵盘装配朝向都不一样。
 * 顺序 = 舵机 id 顺序 = 腿1 左前 / 腿2 左中 / 腿3 左后 / 腿4 右前 / 腿5 右中 / 腿6 右后。
 * 仿真端 lib/hexapod-scene.ts 的 CFG.standServoLegs 必须跟这张表一模一样。 */
export const STAND_DEG: [number, number, number][] = [
  /* ★ 2026-11-28 21:08 实机「存为站姿」写进 Flash 的那 18 个值，
   *   与固件站姿表、lib/hexapod-scene.ts 的 standServoLegs 三处必须一致。 */
  [200.5, 150.8, 87.1], // 腿1 左前
  [180.8, 48.3, 117.1], // 腿2 左中
  [44.0, 150.8, 87.1], // 腿3 左后
  [170.5, 150.8, 87.1], // 腿4 右前
  [134.7, 99.6, 117.1], // 腿5 右中
  [167.6, 150.8, 87.1], // 腿6 右后
];

export default function HexapodContent() {
  const rootRef = useRef<HTMLDivElement | null>(null);
  const apiRef = useRef<SceneAPI | null>(null);

  const [gait, setGait] = useState(0);
  const [speed, setSpeed] = useState(45);
  const [lift, setLift] = useState(50);
  const [stopped, setStopped] = useState(false);
  const [autoDemo, setAutoDemo] = useState(false);
  const [err, setErr] = useState<string | null>(null);

  /* ───────── 摄像头画面（ESP32-S3 OV5640 UDP → 本地 8080）─────────
   * /stream 是标准 MJPEG（multipart/x-mixed-replace），img 直接就能播，
   * 不用 WebRTC 也不用自己解 JPEG。/stats 是同一个服务返回的 JSON。 */
  const [camOn, setCamOn] = useState(true);
  const [camMini, setCamMini] = useState(false);
  const [camFail, setCamFail] = useState(false);
  const [camStat, setCamStat] = useState<{ frames: number; dropped: number } | null>(null);

  /* ───────── 调试台状态 ───────── */
  const [tab, setTab] = useState<"live" | "debug">("live");
  const [wsUp, setWsUp] = useState(false);
  /* 当前连上的 bridge 端口（8765 起，端口自愈会往后顺延） */
  const [wsPort, setWsPort] = useState(WS_PORT_START);
  /** 当前页面所在端口（显示在「页面」灯下面）。空串 = 还没水合。 */
  const [pagePort, setPagePort] = useState("");
  const [dbgOn, setDbgOn] = useState(false);
  const [halted, setHalted] = useState(false);
  /** 标定面板选的关节 0=髋 1=大腿 2=小腿 */
  const [calJi, setCalJi] = useState(0);
  /** 标定面板：直接跳到 tick 的输入框 */
  const [calTick, setCalTick] = useState("");
  /** ★ 即时标定表：固件每次标记都回一行 [CAL]，这里存 18 颗的最新值 */
  type CalRow = { off: number; dir: number; cur: number };
  const [cal, setCal] = useState<(CalRow | null)[]>(() =>
    Array.from({ length: 18 }, () => null),
  );
  /** 标定状态卡片：false = 只看当前选中腿的 3 颗，true = 全部 18 颗 */
  const [calAll, setCalAll] = useState(false);
  const [log, setLog] = useState<string[]>([]);

  /* 链路真实状态。只看 WebSocket 是骗人的：串口断了、板子死了，
   * 页面照样显示「已连 bridge」。真正能控制的前提是三项同时成立：
   *   wsUp（浏览器连上桥） + serial（桥拿到串口） + board（板子还在说话） */
  const [link, setLink] = useState<{
    serial: boolean;
    board: boolean;
    /* M4：输入源（XInput 手柄 或 浏览器摇杆）是否在给数据 */
    pad?: boolean;
    port: string;
    age: number;
  } | null>(null);
  const logRef = useRef<HTMLDivElement | null>(null);
  const [selLeg, setSelLeg] = useState(0);
  /** deg[leg][joint] —— 真实舵机角 0~270
   *  ★ 初值 = **每腿一套**的真机站立位（2026-11-28 逐腿截图实测）。
   *    以前六条腿共用 146/150/87 是错的：真机六个髋舵盘装配零位从 43° 到 284°，
   *    腿2/腿5 的大腿舵盘还是反着装的（58°/96°，别的腿 150°）。
   *    共用一套 → 仿真按腿1 的零位去解释腿1 的 284°，算出 -138°，腿直接飞出去。 */
  const [deg, setDeg] = useState<number[][]>(() =>
    STAND_DEG.map((v) => [...v]),
  );
  const wsRef = useRef<WebSocket | null>(null);

  /* ★ 俯视脚点函数（2026-11-28）：从 scene 模块动态拿到，类型只做 type-import，
   *   不会把 three 拉进 SSR。拿到它才能在右侧画「仿真 vs 真机」对照图。 */
  const [fk, setFk] = useState<((d: number[][]) => FootPt[]) | null>(null);
  /** 原始命令输入框 */
  const [rawCmd, setRawCmd] = useState("");

  /* 支持用 /hexapod#debug 直接打开调试台（收藏夹方便） */
  useEffect(() => {
    setPagePort(window.location.port || (window.location.protocol === "https:" ? "443" : "80"));
  }, []);

  useEffect(() => {
    if (window.location.hash === "#debug") setTab("debug");
  }, []);

  /* 摄像头状态轮询：2 秒一次问 /stats。
   * 用 /stats 而不是靠 img.onError 判断服务死活——MJPEG 流是长连接，
   * 服务挂了 onError 不一定触发，而 stats 请求失败是可靠信号。
   * 服务恢复后 stats 通了就自动把画面挂回来，不用刷新页面。 */
  useEffect(() => {
    /* M4：以前是 if (!camOn) return —— 关掉画面就不轮询了，自检面板的
     * 「相机」灯也就没法判断。现在常驻轮询（2 秒一次，很轻）。 */
    let alive = true;
    const tick = async () => {
      try {
        const r = await fetch("http://127.0.0.1:8080/stats", { cache: "no-store" });
        if (!r.ok) throw new Error(String(r.status));
        const j = (await r.json()) as { frames?: number; dropped?: number };
        if (!alive) return;
        setCamFail(false);
        setCamStat({ frames: j.frames ?? 0, dropped: j.dropped ?? 0 });
      } catch {
        if (alive) setCamFail(true);
      }
    };
    void tick();
    const id = window.setInterval(tick, 2000);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, []);

  useEffect(() => {
    let cancelled = false;
    let api: SceneAPI | null = null;

    (async () => {
      try {
        // 动态引入：SSR 阶段完全不碰 three，避免 window 访问问题
        const mod = await import("@/lib/hexapod-scene");
        // isConnected 检查：StrictMode 下第一次挂载的容器可能已经脱离文档
        if (cancelled || !rootRef.current || !rootRef.current.isConnected) return;

        const inst = mod.initHexapod(rootRef.current);
        // 竞态兜底：init 期间组件被卸载了，立刻清理，别留下野 canvas
        if (cancelled) {
          inst.dispose();
          return;
        }
        api = inst;
        apiRef.current = inst;
        /* ★ 一进页面就按实测站姿表摆好（2026-11-28）：
         *   不推这一下，3D 会先按 CFG 里那套「几何猜的」站姿画，
         *   和真机 Flash 里存的表对不上，用户一眼就看出两边不一样。 */
        STAND_DEG.forEach((S, i) => inst.setLegManual(i, S[0], S[1], S[2]));
        setFk(() => mod.footPoints);
      } catch (e: unknown) {
        setErr(e instanceof Error ? e.message : String(e));
      }
    })();

    return () => {
      cancelled = true;
      api?.dispose();
      apiRef.current = null;
    };
  }, []);

  /* ───────── WebSocket 连 bridge（端口自愈 + 断线重连）───────── */
  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    /* 试到第几个端口了（0 = 8765，1 = 8766 …） */
    let portIdx = 0;
    /* 连上过没有：连上过就锁定端口，只在那个端口上重连；连续失败太多次才重新扫 */
    let locked = false;
    let failStreak = 0;

    const connect = () => {
      if (closed) return;
      const port = WS_PORT_START + portIdx;
      const url = `ws://127.0.0.1:${port}`;
      let w: WebSocket;
      try {
        w = new WebSocket(url);
      } catch {
        timer = setTimeout(connect, 2000);
        return;
      }
      wsRef.current = w;
      w.onopen = () => {
        locked = true;
        failStreak = 0;
        setWsPort(port);
        setWsUp(true);
        /* ★ 2026-11-29：这里以前会自动发 {t:"cal", sub:23} 去拉标定表。
         *   那是 0x02 版本的调试包，固件会当成「要接管」，把主循环钉进
         *   Debug_Loop 整整 10 分钟 —— 表现就是「每刷新一次网页，机器
         *   人就装死一次」。现在挪到真正进调试面板时再拉（见 dbgOn 的 effect）。 */
      };
      w.onclose = () => {
        setWsUp(false);
        setDbgOn(false);
        if (closed) return;
        if (locked) {
          failStreak++;
          /* 同一个端口连续失败 3 次（bridge 可能换端口重启了）→ 重新扫 */
          if (failStreak >= 3) {
            locked = false;
            failStreak = 0;
            portIdx = 0;
          }
          timer = setTimeout(connect, 2000);
        } else {
          /* 没连上过：说明 bridge 不在这个端口，快速轮转下一个（300ms） */
          portIdx = (portIdx + 1) % WS_PORT_COUNT;
          timer = setTimeout(connect, 300);
        }
      };
      w.onerror = () => {
        /* onclose 会跟着来，这里不用管 */
      };
      w.onmessage = (ev) => {
        try {
          const o = JSON.parse(ev.data) as {
            t?: string;
            dbg?: number;
            text?: string;
            serial?: boolean;
            board?: boolean;
            port?: string;
            age_ms?: number;
          };
          if (o.t === "state") setDbgOn(!!o.dbg);
          if (o.t === "link") {
            setLink({
              serial: !!o.serial,
              board: !!o.board,
              port: String(o.port || ""),
              age: Number(o.age_ms || 0),
            });
          }
          if (o.t === "serial" && typeof o.text === "string") {
            /* ★ 接住固件 [CAL] 回显。
             *   bridge 会把好几行串口数据合并成一条 WS 消息发过来，
             *   所以这里必须用全局匹配把所有行都抠出来（只取第一条会漏掉大半）。 */
            const hits = [
              ...o.text.matchAll(
                /\[CAL\] id\s*(\d+)\s+off=([+-]?\d+)\s+dir=(\d+)(?:\s+cur=(\d+))?/g,
              ),
            ];
            /* 跳转回显：>>> [CAL] id%u JUMP tick=%u，拿来更新当前 tick */
            for (const jm of o.text.matchAll(/(?:>>> )?\[CAL\] id\s*(\d+) JUMP tick=(\d+)/g)) {
              const jid = Number(jm[1]);
              const jt = Number(jm[2]);
              if (jid >= 0 && jid < 18) {
                setCal((prev) => {
                  const next = prev.slice();
                  const old = next[jid];
                  if (old) next[jid] = { ...old, cur: jt };
                  return next;
                });
              }
            }
            if (hits.length > 0) {
              setCal((prev) => {
                const next = prev.slice();
                for (const mc of hits) {
                  const cid = Number(mc[1]);
                  if (cid >= 0 && cid < 18) {
                    next[cid] = {
                      off: Number(mc[2]),
                      dir: Number(mc[3]),
                      cur: mc[4] ? Number(mc[4]) : (next[cid]?.cur ?? 0),
                    };
                  }
                }
                return next;
              });
            }
            setLog((prev) => {
              /* ★ 过滤噪音（2026-11-28）：[HB] 心跳和 cyc= 步态行每 20ms 一条，
               *   不滤掉的话命令回显两秒就被冲走，日志区等于没有。 */
              const lines = o
                .text!.split("\n")
                .map((l) => l.trimEnd())
                .filter((l) => l && !l.startsWith("[HB]") && !l.startsWith("cyc="));
              if (lines.length === 0) return prev;
              const next = prev.concat(lines);
              return next.length > 400 ? next.slice(-400) : next;
            });
          }
          if (o.t === "bye") setDbgOn(false);
        } catch {
          /* 忽略非 JSON */
        }
      };
    };

    /* ★ 先问 bridge「你在哪个端口」，问不到再退回上面的盲试。
       bridge 每次启动会把实际用的端口写进 /runtime.json（由 launcher 的静态站转发），
       拿得到就直接连那个端口 —— 省掉从 8765 一路试过去的那几百毫秒；
       拿不到（bridge 还没起来、或是独立跑的旧版本）行为跟以前完全一样。 */
    const bootstrap = async () => {
      try {
        const ctl = new AbortController();
        const tid = setTimeout(() => ctl.abort(), 1500);
        const r = await fetch("/runtime.json", { cache: "no-store", signal: ctl.signal });
        clearTimeout(tid);
        const j = (await r.json()) as { ws_port?: number | string | null };
        const p = Number(j?.ws_port);
        if (Number.isFinite(p) && p >= WS_PORT_START && p < WS_PORT_START + WS_PORT_COUNT) {
          portIdx = p - WS_PORT_START;
        }
      } catch {
        /* 拿不到就算了，盲试兜底 */
      }
      if (!closed) connect();
    };
    bootstrap();
    return () => {
      closed = true;
      if (timer) clearTimeout(timer);
      try {
        wsRef.current?.close();
      } catch {
        /* noop */
      }
      wsRef.current = null;
    };
  }, []);

  const send = useCallback((obj: Record<string, unknown>) => {
    const w = wsRef.current;
    if (w && w.readyState === WebSocket.OPEN) {
      w.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }, []);

  /* ★ 调试中每 5 秒发心跳
   * 固件 10 分钟没收到调试包会自动退出并回 STAND，一退出主循环就把
   * 六条腿全重新摆一遍 —— 表现就是"我只动了一条腿，其他腿也动了"。
   * 心跳只续超时，一个舵机都不碰。 */
  useEffect(() => {
    if (!dbgOn) return;
    /* 进调试面板才拉标定表，让「标定状态」卡片有内容 */
    send({ t: "cal", id: 0, sub: 23 });
    const id = setInterval(() => send({ t: "ping" }), 5000);
    return () => clearInterval(id);
  }, [dbgOn, send]);

  /* ───────── 调试动作 ───────── */
  /** ★ 存站姿：把当前 18 个角度记为站立位（固件写 Flash）
   *  用滑块把腿摆正 → 点这个 → 以后「站起来」就回这个姿态。
   *  固件会先擦 sector 11，把 18 路标定一起写回去，不会丢标定。 */
  const doSaveStand = () => {
    setDbgOn(true);
    send({ t: "stand_save" });
  };

  /** ★「站起来」——回真机站立位，不是全 90°
   *  90° 只是舵机机械中位，18 路一起打 90° 机器人会塌成一团。
   *  真站姿是髋146/大腿150/小腿87；固件那边 all90 已改成按 IK 算 STAND 位，
   *  所以这里只负责把滑块和 3D 同步成站立位。 */
  const doAll90 = () => {
    setDeg(STAND_DEG.map((v) => [...v]));
    setDbgOn(true);
    send({ t: "all90" });
    // 3D 手动姿态也逐腿同步成各自的站立角，不能六条腿塞同一个值
    for (let i = 0; i < 6; i++) {
      const S = STAND_DEG[i];
      apiRef.current?.setLegManual(i, S[0], S[1], S[2]);
    }
  };

  /* ★ 下发全部：把当前 18 个滑块的角度整包推给固件。
   * 用途：调好一个姿态 → 一键复现；也用于把当前姿态落到日志里存档。
   * 30ms 间隔，避免一次塞满串口队列（固件队列深 16）。 */
  const doPushAll = () => {
    setDbgOn(true);
    setHalted(false);
    let n = 0;
    const timer = setInterval(() => {
      const i = n++;
      if (i >= 18) {
        clearInterval(timer);
        return;
      }
      const leg = Math.floor(i / 3);
      const joint = i % 3;
      send({ t: "servo", id: i, deg: deg[leg][joint] });
      apiRef.current?.setLegManual(leg, deg[leg][0], deg[leg][1], deg[leg][2]);
    }, 30);
  };

  /* ★ 逐颗标定：sub 对应固件 DBG_CAL 子命令
   *   1/2/3/4/5/6 = +5/+1/-1/-5/+10/-10 的偏移微调
   *   11 = 单颗偏移清零   13 = 反向 dir   10 = 全体摆到标定姿态
   *   22 = 存 Flash   23 = 打印全部   24 = 读回   25 = 恢复默认
   * ★ 2026-11-28 起固件改成偏移模型，回显是 [CAL] id%u off=%+d dir=%u cur=%u
   * 固件回复写在 serial.log 的 [CAL] 行。 */
  const sendCal = (ji: number, sub: number) => {
    if (!wsUp) return;
    setDbgOn(true);
    setHalted(false);
    send({ t: "cal", id: selLeg * 3 + ji, sub });
  };

  /* ★ 直接跳到指定 tick：输入 60~700 回车即到，不用一格一格点 +1。 */
  const sendJump = () => {
    const v = Number(calTick);
    if (!wsUp || !Number.isFinite(v)) return;
    setDbgOn(true);
    setHalted(false);
    send({ t: "cal", id: selLeg * 3 + calJi, tick: Math.round(v) });
  };

  /* 滑块的角度换算成 tick：和固件 DegToTickFor 同一套分段线性映射，
  /* 滑块角度 → tick：和固件 Servo_DegToTickFor 走同一条基准斜线
   * （184→430 覆盖 180°，往上按同一斜率外推），再叠加该颗的偏移量。
   * 只用于拖动滑块时的预估显示，真值以设备回显的 cur 为准。 */
  const degToTick = (c: CalRow, deg: number): number => {
    const d = Math.max(0, Math.min(270, deg));
    const base = 184 + Math.round((d * 246) / 180);
    return Math.max(60, Math.min(700, base + (c?.off ?? 0)));
  };

  /* ══════ 俯视对照图 + 命令面板（2026-11-28）══════ */

  /** 六边形连线顺序：腿1左前→2左中→3左后→6右后→5右中→4右前
   *  （按 CFG.legs 的下标，不这么排会连成麻花） */
  const POLY_ORDER = [0, 1, 2, 5, 4, 3];

  /** 当前滑块值算出来的脚点 */
  const fp = useMemo(() => (fk ? fk(deg) : []), [fk, deg]);
  /** 站姿表算出来的基准脚点 */
  const fpBase = useMemo(() => (fk ? fk(STAND_DEG) : []), [fk]);

  /** 一条命令执行完写一行日志。返回 false 说明 WebSocket 没通，没发出去。 */
  const fireCmd = (label: string, run: () => boolean) => {
    let ok = false;
    try {
      ok = run();
    } catch (e: unknown) {
      setLog((L) => [...L, `✗ ${label} ${e instanceof Error ? e.message : "异常"}`].slice(-40));
      return;
    }
    const t = new Date().toLocaleTimeString("zh-CN", { hour12: false });
    setLog((L) =>
      [...L, ok ? `✓ ${label} → 已发 ${t}` : `✗ ${label} → 链路没通`].slice(-40),
    );
  };

  /** 原始 JSON：直接甩给 bridge，排查时不用改代码重新编译 */
  const sendRaw = (): boolean => {
    const txt = rawCmd.trim();
    if (!txt) return false;
    try {
      const o = JSON.parse(txt) as Record<string, unknown>;
      return send(o);
    } catch {
      setLog((L) => [...L, "✗ JSON 语法不对"].slice(-40));
      return false;
    }
  };

  /** 命令表：都是固件真认的命令（见 main.c 的 DBG_* 定义） */
  const CMD_GROUPS: {
    name: string;
    items: { k: string; label: string; note: string; warn?: boolean; run: () => boolean }[];
  }[] = [
    {
      name: "动作",
      items: [
        {
          k: "stand",
          label: "站起来",
          note: "回站立位，读板子里存的那张站姿表",
          run: () => {
            doAll90();
            return true;
          },
        },
        {
          k: "save",
          label: "存站姿",
          note: "把当前 18 路写进 Flash（sector 11）",
          run: () => {
            doSaveStand();
            return true;
          },
        },
        {
          k: "stop",
          label: "急停",
          note: "18 颗立刻停在当前位置",
          warn: true,
          run: () => {
            setHalted(true);
            return send({ t: "stop" });
          },
        },
        {
          k: "exit",
          label: "退出调试",
          note: "放权给 STAND 步态，腿重新按站姿表摆",
          run: () => {
            const ok = send({ t: "exit" });
            setDbgOn(false);
            return ok;
          },
        },
      ],
    },
    {
      name: "诊断",
      items: [
        {
          k: "dump",
          label: "回读 18 路",
          note: "读 PCA9685 寄存器，看命令到底写没写进去",
          run: () => send({ t: "raw", cmd: 7 }),
        },
        {
          k: "scan41",
          label: "全量取证",
          note: "两块板 MODE1/MODE2/PRESCALE + 0x41 全 16 通道",
          run: () => send({ t: "raw", cmd: 11 }),
        },
        {
          k: "sw40",
          label: "扫 0x40",
          note: "0x40 板通道扫描（不经映射表）",
          run: () => send({ t: "raw", cmd: 10, srv: 0 }),
        },
        {
          k: "sw41",
          label: "扫 0x41",
          note: "0x41 板通道扫描（不经映射表）",
          run: () => send({ t: "raw", cmd: 10, srv: 1 }),
        },
        {
          k: "cal23",
          label: "打印标定",
          note: "18 颗的 offset / dir 全表",
          run: () => send({ t: "cal", id: 0, sub: 23 }),
        },
        {
          k: "cal24",
          label: "读回标定",
          note: "从 Flash 读回来对一遍",
          run: () => send({ t: "cal", id: 0, sub: 24 }),
        },
      ],
    },
  ];

  /* ══════ 网页驾驶（2026-11-28）══════
   * 目的：不插手柄，用网页按钮也能让机器人走。
   * 原理：固件只认 16 字节手柄包，网页照样发同样的包，板子分不出谁发的。
   * 三家开源项目的做法也对齐了：
   *   按住期间持续重发（rookidroid 网页 150ms，我们直接跟固件的 50Hz）
   *   + 松手立刻补零 + 500ms 固件兜底（PAD_TIMEOUT_MS）。 */
  const [spd, setSpd] = useState(60);            // 速度 0~100%
  const [gaitMode, setGaitMode] = useState(0);   // 0 三角 / 1 波纹
  const spdRef = useRef(60);
  const gaitRef = useRef(0);
  const driveRef = useRef<{ vx: number; vy: number; w: number; h: number } | null>(null);
  /* 用 number 而不是 ReturnType<typeof setInterval>：@types/node 在场时
   *  那个类型会解析成 NodeJS.Timeout，和 window.setInterval 的 number 对不上。 */
  const driveTimer = useRef<number | null>(null);

  /* ★ 蹲下：h 打满 -1.0，固件那边 gait_zoff = -GAIT_Z_RANGE = -50mm。
   *   PC 侧扫过可达性：机身高降 5cm 时六腿 rr=17.5（上限 L2+L3=18.6），
   *   膝角比站姿多 52°；降到 7cm 六条腿全部越界、IK 打回中位会摔，
   *   所以固件里 GAIT_Z_RANGE 钉在 5.0。
   *   crouchRef 用 ref 而不是 state：haltDrive/startDrive 都是 useCallback，
   *   依赖里挂 state 会让定时器每次重开。 */
  const CROUCH_H = -32767;
  const crouchRef = useRef(false);
  /* 绕圈走 / 一次性动作的互斥标志。
   *   这两个 state 特意声明在 haltDrive 之前：haltDrive 要在里面把绕圈关掉。 */
  const circleRef = useRef(false);
  const [circle, setCircle] = useState(false);
  const busyRef = useRef(false);
  const [busy, setBusy] = useState<string | null>(null);

  const padNow = useCallback(
    (vx: number, vy: number, w: number, h: number, flags = 0) =>
      send({
        t: "pad",
        vx,
        /* ★ 2026-12-06 实测：固件里 gait_lat 正=向右，但 UI 按键表按
         *   “vy 正=向右” 发出去，实车却是反的（按左走右）。
         *   在唯一出口这取反，按键 / 舞蹈 / 所有前端来源一次性纠正，
         *   按键表自身不用动。 */
        vy: -vy, // 横移 → gait_lat
        w,
        h, //              机身升降 → gait_zoff（±GAIT_Z_RANGE = 25mm）
        gait: gaitRef.current,
        speed: Math.round((spdRef.current / 100) * 255),
        flags,
      }),
    [send],
  );

  /** 松手：立刻补 3 帧全 0，机器人当场停，不用等固件 500ms 超时。
   *  ★ 蹲着的时候 h 得留着，不然一松手就等于自己站起来。 */
  const haltDrive = useCallback(() => {
    driveRef.current = null;
    if (circleRef.current) {
      circleRef.current = false;
      setCircle(false);
    }
    if (driveTimer.current !== null) {
      window.clearInterval(driveTimer.current);
      driveTimer.current = null;
    }
    const hv = crouchRef.current ? CROUCH_H : 0;
    for (let i = 0; i < 3; i++) window.setTimeout(() => padNow(0, 0, 0, hv), i * 20);
    if (crouchRef.current) {
      /* 蹲姿必须持续喂包：bridge 500ms 收不到就停发，固件 pad_link 一断
       *   gait_zoff 立刻归零 —— 表现就是蹲下去一秒又自己站起来了。 */
      driveTimer.current = window.setInterval(() => padNow(0, 0, 0, CROUCH_H), 50);
    }
  }, [padNow]);

  /** 按住方向键：开一个 50Hz 的定时器持续发，直到松手。 */
  const startDrive = useCallback(
    (vx: number, vy: number, w: number, h: number) => {
      /* 调试模式占着串口时，bridge 会直接把手柄包丢掉（pc_pad_bridge.py 517），
       * 所以点方向键先自己退出调试，否则按下去纹丝不动还找不到原因。 */
      if (dbgOn) {
        send({ t: "exit" });
        setDbgOn(false);
      }
      if (circleRef.current) {
        circleRef.current = false;
        setCircle(false);
      }
      /* ★ 蹲着也能走：把 h 换成蹲姿值，方向键照常生效，
       *   蹲着迈步正是六足最好看的地方。 */
      const hh = crouchRef.current ? CROUCH_H : h;
      driveRef.current = { vx, vy, w, h: hh };
      padNow(vx, vy, w, hh);
      if (driveTimer.current === null) {
        driveTimer.current = window.setInterval(() => {
          const d = driveRef.current;
          if (d) padNow(d.vx, d.vy, d.w, d.h);
        }, 50);
      }
    },
    [dbgOn, padNow, send],
  );

  /** 一次性功能键：站立撑起 / 换步态 / 急停（flags bit0 STOP · bit1 GAIT · bit3 站立） */
  const sendFlag = useCallback(
    (flags: number) => {
      if (dbgOn) {
        send({ t: "exit" });
        setDbgOn(false);
      }
      padNow(0, 0, 0, 0, flags);
      window.setTimeout(() => padNow(0, 0, 0, 0), 120);
    },
    [dbgOn, padNow, send],
  );

  /** ★ 蹲下 / 站起：一个按钮来回切。
   *  蹲 = h 打满 -1.0（机身降 50mm，IK 允许的最大深度），并开 50Hz 保活；
   *  再点一下 = h 归零回站姿。蹲着按方向键照样能走（startDrive 会带上 h）。 */
  const [crouch, setCrouch] = useState(false);
  const toggleCrouch = useCallback(() => {
    const next = !crouchRef.current;
    crouchRef.current = next;
    setCrouch(next);

    if (dbgOn) {
      send({ t: "exit" });
      setDbgOn(false);
    }

    const hv = next ? -32767 : 0;
    if (driveTimer.current !== null) {
      window.clearInterval(driveTimer.current);
      driveTimer.current = null;
    }
    driveRef.current = { vx: 0, vy: 0, w: 0, h: hv };
    padNow(0, 0, 0, hv);
    driveTimer.current = window.setInterval(() => {
      const d = driveRef.current;
      if (d) padNow(d.vx, d.vy, d.w, d.h);
    }, 50);
  }, [dbgOn, padNow, send]);

  /** ★ 绕圈走：前进 + 转向同时给，机器人画圆。
   *  九宫格是按住式，一根手指按不了两个键，所以这里做成开关。
   *  vx/w 各留 2/3 量程：两个都打满会变成原地急转小圈，六条腿互相踩。 */
  const toggleCircle = useCallback(() => {
    const next = !circleRef.current;
    circleRef.current = next;
    setCircle(next);

    if (dbgOn) {
      send({ t: "exit" });
      setDbgOn(false);
    }
    if (driveTimer.current !== null) {
      window.clearInterval(driveTimer.current);
      driveTimer.current = null;
    }
    if (!next) {
      haltDrive();
      return;
    }
    const h = crouchRef.current ? CROUCH_H : 0;
    driveRef.current = { vx: 20000, vy: 0, w: 12000, h };
    padNow(20000, 0, 12000, h);
    driveTimer.current = window.setInterval(() => {
      const d = driveRef.current;
      if (d) padNow(d.vx, d.vy, d.w, d.h);
    }, 50);
  }, [dbgOn, haltDrive, padNow, send]);

  /** ★ 按时间表发一串动作帧，跑完自动归位并恢复保活。
   *  这些动作只用 pad 通道现有的 vx/vy/w/h 四个量，固件一行都不用改。 */
  const runCue = useCallback(
    (name: string, frames: { dt: number; vx?: number; vy?: number; w?: number; h?: number }[]) => {
      if (busyRef.current) return;   /* 正在跑就不叠，免得两段序列打架 */
      if (dbgOn) {
        send({ t: "exit" });
        setDbgOn(false);
      }
      if (circleRef.current) {
        circleRef.current = false;
        setCircle(false);
      }
      if (driveTimer.current !== null) {
        window.clearInterval(driveTimer.current);
        driveTimer.current = null;
      }
      driveRef.current = null;
      busyRef.current = true;
      setBusy(name);

      const base = crouchRef.current ? CROUCH_H : 0;
      let t = 0;
      for (const fr of frames) {
        t += fr.dt;
        window.setTimeout(() => padNow(fr.vx ?? 0, fr.vy ?? 0, fr.w ?? 0, fr.h ?? base), t);
      }
      window.setTimeout(() => {
        driveRef.current = { vx: 0, vy: 0, w: 0, h: base };
        padNow(0, 0, 0, base);
        if (driveTimer.current === null) {
          driveTimer.current = window.setInterval(() => {
            const d = driveRef.current;
            if (d) padNow(d.vx, d.vy, d.w, d.h);
          }, 50);
        }
        busyRef.current = false;
        setBusy(null);
      }, t + 60);
    },
    [dbgOn, padNow, send],
  );

  /** 点头：机身整体上下三次。h 负 = 下沉，正 = 抬升（别记反）。 */
  const doNod = useCallback(() => {
    runCue("点头", [
      { dt: 0, h: 0 },
      { dt: 240, h: -14000 },
      { dt: 240, h: 6000 },
      { dt: 240, h: -14000 },
      { dt: 240, h: 6000 },
      { dt: 240, h: -14000 },
      { dt: 240, h: 0 },
    ]);
  }, [runCue]);

  /** 跳舞：24 拍编排，扭 / 摆 / 绕 / 颠 四段拼起来。
   *  ★ 每拍必须 < 500ms（固件 pad 断连超时就停），所以 240ms 一拍。
   *  ★ w 正 = 左转，vy 正 = 向右，h 正 = 抬高 —— 这三个符号别再记反。 */
  const doDance = useCallback(() => {
    const T = 240;
    runCue("跳舞", [
      { dt: 0, h: 0 },
      /* ① 原地扭 8 拍：左右转 + 上下颠，一拍一沉一浮 */
      { dt: T, w: 9000, h: -8000 },
      { dt: T, w: -9000, h: 8000 },
      { dt: T, w: 9000, h: -8000 },
      { dt: T, w: -9000, h: 8000 },
      { dt: T, w: 9000, h: -8000 },
      { dt: T, w: -9000, h: 8000 },
      { dt: T, w: 9000, h: -8000 },
      { dt: T, w: -9000, h: 8000 },
      /* ② 横着摆 4 拍 */
      { dt: T, vy: 12000, h: -6000 },
      { dt: T, vy: -12000, h: 6000 },
      { dt: T, vy: 12000, h: -6000 },
      { dt: T, vy: -12000, h: 6000 },
      /* ③ 正着绕两圈】 */
      { dt: T, vx: 13000, w: 11000, h: -5000 },
      { dt: T, vx: 13000, w: 11000, h: 5000 },
      { dt: T, vx: 13000, w: 11000, h: -5000 },
      { dt: T, vx: 13000, w: 11000, h: 5000 },
      /* ④ 倒着绕两圈 */
      { dt: T, vx: -13000, w: -11000, h: -5000 },
      { dt: T, vx: -13000, w: -11000, h: 5000 },
      { dt: T, vx: -13000, w: -11000, h: -5000 },
      { dt: T, vx: -13000, w: -11000, h: 5000 },
      /* ⑤ 收尾颠三下，站稳 */
      { dt: T, h: -12000 },
      { dt: T, h: 8000 },
      { dt: T, h: -12000 },
      { dt: T, h: 8000 },
      { dt: T, h: 0 },
    ]);
  }, [runCue]);

  /** 伸懒腰：蹲到底憋半秒，再猛撑起来，最后落回站姿。 */
  const doStretch = useCallback(() => {
    runCue("伸懒腰", [
      { dt: 0, h: 0 },
      { dt: 420, h: CROUCH_H },
      { dt: 520, h: CROUCH_H },
      { dt: 200, h: 16000 },
      { dt: 380, h: 16000 },
      { dt: 320, h: 0 },
    ]);
  }, [runCue]);

  useEffect(() => {
    spdRef.current = spd;
  }, [spd]);
  useEffect(() => {
    gaitRef.current = gaitMode;
  }, [gaitMode]);

  /* ★ 页面切走 / 失焦必须停：不然你在别的窗口干活，机器人还在原地走。
   *   rookidroid 的网页也是这么处理的（页面切后台 → 500ms 自己停）。 */
  useEffect(() => {
    const onBlur = () => haltDrive();
    window.addEventListener("blur", onBlur);
    return () => {
      window.removeEventListener("blur", onBlur);
      haltDrive();
    };
  }, [haltDrive]);

  /** 九宫格现在是**纯平移盘**：前后 + 横移，8 个方向。转向单独一行。
   *  vx 正 = 前进；vy 正 = 向右（★ 实测左右反了就把 vy 正负号对调，只此一处）。 */
  const DIRS = [
    { k: "fl", vx: 30000, vy: -30000, w: 0, h: 0, label: "◤", tip: "左前" },
    { k: "f", vx: 30000, vy: 0, w: 0, h: 0, label: "▲", tip: "前进" },
    { k: "fr", vx: 30000, vy: 30000, w: 0, h: 0, label: "◥", tip: "右前" },
    { k: "sl", vx: 0, vy: -30000, w: 0, h: 0, label: "◀", tip: "左横移（螃蟹步）" },
    { k: "stop", vx: 0, vy: 0, w: 0, h: 0, label: "■", tip: "停" },
    { k: "sr", vx: 0, vy: 30000, w: 0, h: 0, label: "▶", tip: "右横移（螃蟹步）" },
    { k: "bl", vx: -30000, vy: -30000, w: 0, h: 0, label: "◣", tip: "左后" },
    { k: "b", vx: -30000, vy: 0, w: 0, h: 0, label: "▼", tip: "后退" },
    { k: "br", vx: -30000, vy: 30000, w: 0, h: 0, label: "◢", tip: "右后" },
  ];

  /** 原地转向（不走动）。w 正 = 右转。 */
  const TURNS = [
    { k: "tl", vx: 0, vy: 0, w: -30000, h: 0, label: "↺", tip: "原地左转" },
    { k: "tr", vx: 0, vy: 0, w: 30000, h: 0, label: "↻", tip: "原地右转" },
  ];

  /** 机身升降：h 正 = 抬高（只平移脚端 Z，站位 X/Y 不动）。*/
  /* 机身升降：h 正 = 抬高。
   *   固件 Z = GAIT_Z_STAND - gait_zoff，而 Z 是「脚端相对髋」的坐标：
   *   h 为正 → Z 更负 → 脚离髋更远 → 腿伸直把机身顶起来 → 抬高。
   *   反过来说，蹲下（机身下沉）是 h 为负，脚往髋这边收。 */
  const LIFTS = [
    { k: "dn", vx: 0, vy: 0, w: 0, h: -30000, label: "机身降低", tip: "降低" },
    { k: "up", vx: 0, vy: 0, w: 0, h: 30000, label: "机身抬高", tip: "抬高" },
  ];

  /** 按住才动的按钮。三层松手保障都挂在这里：
   *  pointerup / pointercancel / 丢失捕获 —— 手指滑出按钮也不会卡住不停。 */
  const holdBtn = (
    label: string,
    tip: string,
    v: { vx: number; vy: number; w: number; h: number },
    extra = "",
  ) => (
    <button
      type="button"
      title={tip}
      disabled={!wsUp}
      onPointerDown={(e) => {
        e.preventDefault();
        try {
          e.currentTarget.setPointerCapture(e.pointerId);
        } catch {
          /* 捕获失败就靠 up/leave 兜底 */
        }
        startDrive(v.vx, v.vy, v.w, v.h);
      }}
      onPointerUp={haltDrive}
      onPointerCancel={haltDrive}
      onLostPointerCapture={haltDrive}
      onContextMenu={(e) => e.preventDefault()}
      className={`touch-none select-none rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-2 leading-none text-[rgb(var(--color-text))] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] active:bg-[rgb(var(--color-accent))] active:text-[#0b0b0f] disabled:opacity-35 ${extra}`}
    >
      {label}
    </button>
  );

  const setOne = (leg: number, joint: number, v: number) => {
    setHalted(false);
    const next = deg.map((r) => [...r]);
    next[leg][joint] = v;
    setDeg(next);
    setDbgOn(true);
    apiRef.current?.setLegManual(leg, next[leg][0], next[leg][1], next[leg][2]);
    /* 舵机编号 = 腿号 × 3 + 关节号（和固件 gait_list[18] 的顺序一致）*/
    const sid = leg * 3 + joint;
    send({ t: "servo", id: sid, deg: v });
    /* ★ 拖滑块也要更新「当前 tick」，否则面板上显示的还是上一次微调的旧值，
     *   你会照着旧数字去标记 —— 前面 t0 和 t90 撞车就是这么来的。 */
    setCal((prev) => {
      const old = prev[sid];
      if (!old) return prev;
      const nx = prev.slice();
      nx[sid] = { ...old, cur: degToTick(old, v) };
      return nx;
    });
  };

  const doExit = () => {
    send({ t: "exit" });
    setDbgOn(false);
    apiRef.current?.clearAllManual();
  };

  /* ★ 急停：固件立刻打断插值，所有舵机停在当前位置并锁定。
     之后点任意舵机滑块才会解除锁定。 */
  /* ★ 手柄直送：
     浏览器 Gamepad API 读得到这只手柄，Windows 的 XInput 读出来全 0，
     所以摇杆量由网页转给 bridge，bridge 再打成 16 字节包发串口。 */
  useEffect(() => {
    /* ★★ 默认关闭网页转发手柄 ★★
     *   pc_pad_bridge.py 直读 XInput 已经实测正常（摇杆、扳机、按键全读得到），
     *   而网页一旦发 pad 包，就会刷新 bridge 的 PAD_WS_AT，
     *   把真手柄的包压掉 0.5 秒 —— 固件那边看到的就是一串零，机器人不动。
     *   留这个开关只为在 XInput 万一读不到时还能退回浏览器 Gamepad API。 */
    const WEB_FORWARD = false;
    if (!WEB_FORWARD || !wsUp) return;
    const id = setInterval(() => {
      const pads = navigator.getGamepads ? navigator.getGamepads() : [];
      let pad: Gamepad | null = null;
      for (const p of pads) {
        if (p && p.connected) { pad = p; break; }
      }
      if (!pad) return;
      const ax = pad.axes;
      const bt = pad.buttons;
      const dz = (v: number) =>
        Math.abs(v) < 0.15 ? 0 : (v - Math.sign(v) * 0.15) / 0.85;
      const i16 = (v: number) => Math.round(dz(v) * 32767);
      send({
        t: "pad",
        vx: i16(-(ax[1] ?? 0)),
        vy: i16(ax[0] ?? 0),
        w: i16(ax[2] ?? 0),
        h: i16(-(ax[3] ?? 0)),
        gait: 0,
        speed: 200,
        flags: bt[0]?.pressed ? 1 : 0,
      });
    }, 50);
    return () => clearInterval(id);
  }, [wsUp, send]);

  /* 串口窗口自动滚到底 */
  useEffect(() => {
    const el = logRef.current;
    if (el) el.scrollTop = el.scrollHeight;
  }, [log]);

  const doStop = () => {
    send({ t: "stop" });
    setHalted(true);
  };

  return (
    <div className="mx-auto max-w-[1440px] px-4 pt-8 pb-14 sm:px-6">
      <header className="mb-5">
        <h1 className="text-2xl font-semibold tracking-tight">
          六足机器人 <span className="text-[rgb(var(--color-accent))]">本机调试台</span>
        </h1>
        <p className="mt-1.5 text-sm text-[rgb(var(--color-text-muted))]">
          手柄实时驱动 18 个舵机，三角步态。右侧角度可直接对照真机刻度 ——
          <span className="text-[rgb(var(--color-text))]">舵机角 = 90 + 关节偏角</span>。
        </p>
      </header>

      {err && (
        <div className="mb-4 rounded-lg border border-red-500/40 bg-red-500/10 px-4 py-3 text-sm text-red-400">
          3D 场景初始化失败：{err}
        </div>
      )}

      <div
        ref={rootRef}
        className="flex flex-col overflow-hidden rounded-xl border border-[rgb(var(--color-border))] lg:h-[78vh] lg:min-h-[620px] lg:flex-row"
      >
        {/* 3D 区 */}
        <div
          data-stage
          className="relative min-h-[420px] flex-1 overflow-hidden bg-[#0b0d12] lg:min-h-0"
        >
          <div className="pointer-events-none absolute left-4 top-4 text-[11px] tracking-wide text-white/35">
            HEXAPOD <span className="text-[#c084fc]">18 DOF</span> · GAIT SIMULATOR
          </div>
          <div
            data-padstate
            className="pointer-events-none absolute right-4 top-4 text-right text-[11px] leading-relaxed text-white/40"
          >
            正在初始化…
          </div>
          <div className="pointer-events-none absolute left-4 top-9 text-[11px] leading-relaxed text-white/25">
            拖拽旋转 · 滚轮缩放 · 右键平移
          </div>

          {/* 摄像头画面浮窗（ESP32-S3 OV5640）—— 左下角挂件
              bottom 80px：控制条实测顶边距 stage 底 64px，留 16px 呼吸 */}
          {camOn && (
            <div className="absolute bottom-[80px] left-4 z-40 w-[320px] overflow-hidden rounded-[10px] border border-white/[0.14] bg-[#0d1117] shadow-[0_10px_30px_rgba(0,0,0,0.6)]">
              <div className="flex h-[26px] select-none items-center gap-1.5 border-b border-white/10 bg-gradient-to-b from-[#1a212c] to-[#151b25] pl-2.5 pr-1.5">
                <span
                  className={`h-1.5 w-1.5 shrink-0 rounded-full ${
                    camFail
                      ? "bg-[#ff6b6b]"
                      : "bg-[#3ddc84] shadow-[0_0_6px_#3ddc84]"
                  }`}
                />
                <span className="flex-1 text-[10.5px] tracking-wide text-[#8b96a8]">
                  CAM · OV5640
                </span>
                <span className="text-[10px] tabular-nums text-[#5c6678]">
                  {camFail
                    ? "未连接"
                    : camStat
                      ? `${camStat.frames} 帧${camStat.dropped > 0 ? ` · 丢 ${camStat.dropped}` : ""}`
                      : "…"}
                </span>
                <button
                  type="button"
                  title={camMini ? "展开" : "收起"}
                  onClick={() => setCamMini((v) => !v)}
                  className="h-[17px] w-[17px] rounded bg-[#232b39] text-[11px] leading-[15px] text-[#8b96a8] transition hover:bg-[#2c3648] hover:text-white"
                >
                  {camMini ? "▢" : "—"}
                </button>
                <button
                  type="button"
                  title="关闭"
                  onClick={() => setCamOn(false)}
                  className="h-[17px] w-[17px] rounded bg-[#232b39] text-[12px] leading-[15px] text-[#8b96a8] transition hover:bg-[#ff6b6b]/30 hover:text-[#ff6b6b]"
                >
                  ×
                </button>
              </div>
              {!camMini &&
                (camFail ? (
                  <div className="flex h-[214px] w-full flex-col items-center justify-center gap-1 bg-black text-[11px] leading-relaxed text-white/25">
                    <span>摄像头未连接</span>
                    <span className="text-[10px] text-white/15">
                      接收端 :8080 没在跑
                    </span>
                  </div>
                ) : (
                  /* MJPEG 长连接：浏览器原生就能解，不需要 canvas */
                  <img
                    src="http://127.0.0.1:8080/stream"
                    alt="ESP32-S3 camera"
                    className="block h-[214px] w-full bg-black object-cover"
                  />
                ))}
            </div>
          )}

          {/* 悬浮控制条 */}
          <div className="absolute inset-x-4 bottom-4 flex flex-wrap items-center gap-3 rounded-xl border border-white/10 bg-[#111620]/90 px-4 py-2.5 backdrop-blur">
            <span className="text-[11px] text-white/45">步态</span>
            <button
              type="button"
              onClick={() => {
                const n = (gait + 1) % 2;
                setGait(n);
                apiRef.current?.setGait(n);
              }}
              className={`rounded-lg border px-3 py-1 text-xs transition ${
                gait === 0
                  ? "border-[#0ea5e9] bg-[#0ea5e9]/15 text-[#0ea5e9]"
                  : "border-white/10 bg-white/5 text-white/70 hover:border-[#0ea5e9]/60"
              }`}
            >
              {gait === 0 ? "三角步态" : "波纹步态"}
            </button>

            <span className="text-[11px] text-white/45">速度</span>
            <input
              type="range"
              min={0}
              max={100}
              value={speed}
              onChange={(e) => {
                const v = Number(e.target.value);
                setSpeed(v);
                apiRef.current?.setSpeed(v / 100);
              }}
              className="h-1 w-28 cursor-pointer appearance-none rounded bg-white/15 accent-[#0ea5e9]"
            />
            <span className="w-9 text-[11px] tabular-nums text-white/50">{speed}%</span>

            <span className="text-[11px] text-white/45">抬腿</span>
            <input
              type="range"
              min={0}
              max={100}
              value={lift}
              onChange={(e) => {
                const v = Number(e.target.value);
                setLift(v);
                apiRef.current?.setLift(v / 100);
              }}
              className="h-1 w-24 cursor-pointer appearance-none rounded bg-white/15 accent-[#0ea5e9]"
            />

            <button
              type="button"
              onClick={() => {
                setStopped(!stopped);
                apiRef.current?.toggleStop();
              }}
              className={`rounded-lg border px-3 py-1 text-xs transition ${
                stopped
                  ? "border-[#ff6b6b] bg-[#ff6b6b]/15 text-[#ff6b6b]"
                  : "border-white/10 bg-white/5 text-white/70 hover:border-[#ff6b6b]/60"
              }`}
            >
              急停
            </button>

            <button
              type="button"
              onClick={() => {
                setAutoDemo(!autoDemo);
                apiRef.current?.toggleAuto();
              }}
              className={`rounded-lg border px-3 py-1 text-xs transition ${
                autoDemo
                  ? "border-[#2bd6a0] bg-[#2bd6a0]/15 text-[#2bd6a0]"
                  : "border-white/10 bg-white/5 text-white/70 hover:border-[#2bd6a0]/60"
              }`}
            >
              自动演示
            </button>

            <button
              type="button"
              onClick={() => setCamOn((v) => !v)}
              className={`rounded-lg border px-3 py-1 text-xs transition ${
                camOn
                  ? "border-[#c084fc] bg-[#c084fc]/15 text-[#c084fc]"
                  : "border-white/10 bg-white/5 text-white/70 hover:border-[#c084fc]/60"
              }`}
            >
              画面
            </button>

            <span className="ml-auto text-[11px] tabular-nums text-white/35" data-fps>
              —
            </span>
          </div>
        </div>

        {/* 18 舵机读数 */}
        <aside
          data-servos
          className="w-full flex-none overflow-y-auto border-t border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-soft))] p-3.5 lg:w-[310px] lg:border-l lg:border-t-0"
        >
          {/* 标签切换 */}
          <div className="mb-3 grid grid-cols-2 gap-1 rounded-lg bg-[rgb(var(--color-bg-mute))] p-1">
            {(["live", "debug"] as const).map((k) => (
              <button
                key={k}
                type="button"
                onClick={() => setTab(k)}
                className={`rounded-md px-2 py-1 text-[12px] transition ${
                  tab === k
                    ? "bg-[rgb(var(--color-bg-soft))] font-medium text-[rgb(var(--color-text))] shadow-sm"
                    : "text-[rgb(var(--color-text-muted))] hover:text-[rgb(var(--color-text))]"
                }`}
              >
                {k === "live" ? "控制台" : "舵机调试"}
                {k === "debug" && dbgOn && (
                  <span className="ml-1 inline-block h-1.5 w-1.5 rounded-full bg-[#2bd6a0] align-middle" />
                )}
              </button>
            ))}
          </div>

          {tab === "live" ? (
            <>
              {/* ══ ① 六灯自检 ══
                  M4：一条链路上任何一环断了，这里直接告诉你断在哪。
                  页面 → 桥 → 串口 → 板子 是主控链路；
                  相机、手柄是两个独立的旁路，各自单独一盏。
                  三态：绿=正常 / 红=不通 / 灰=还不知道（比如旧版 bridge 没这个字段） */}
              <div className="mb-2.5 grid grid-cols-3 gap-1">
                {[
                  {
                    k: "page",
                    on: true as boolean | null,
                    name: "页面",
                    /* 动态读当前端口 —— 以前写死 3000，前端挪到 3002 或别人机器上
                       就变成假信息了。预渲染时是空，水合后填上。 */
                    sub: pagePort,
                  },
                  {
                    k: "bridge",
                    on: wsUp as boolean | null,
                    name: "桥",
                    sub: wsUp ? String(wsPort) : "未连",
                  },
                  {
                    k: "serial",
                    on: (link ? !!link.serial : false) as boolean | null,
                    name: "串口",
                    sub: link?.serial ? link.port || "已接" : "未接",
                  },
                  {
                    k: "board",
                    on: (link ? !!link.board : false) as boolean | null,
                    name: "板子",
                    sub: link?.board ? "通信中" : "无回包",
                  },
                  {
                    k: "cam",
                    on: !camFail as boolean | null,
                    name: "相机",
                    sub: camFail ? "不通" : "8080",
                  },
                  {
                    k: "pad",
                    /* ★ 字段缺失（旧版 bridge 没发 pad）显示灰色「未知」，
                       不能默认红色 —— 那会把手柄好好的误报成故障。 */
                    on: (link ? (link.pad === undefined ? null : !!link.pad) : false) as
                      | boolean
                      | null,
                    name: "手柄",
                    sub: link?.pad ? "就绪" : link?.pad === undefined ? "未知" : "未检测",
                  },
                ].map((c) => (
                  <div
                    key={c.k}
                    className={`flex min-w-0 items-center gap-1.5 rounded-md border px-2 py-1 ${
                      c.on === null
                        ? "border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))]"
                        : c.on
                          ? "border-[#2bd6a0]/40 bg-[#2bd6a0]/10"
                          : "border-red-500/35 bg-red-500/5"
                    }`}
                    title={`${c.k}: ${c.on === null ? "未知" : c.on ? "正常" : "不通"}`}
                  >
                    <span
                      className={`h-1.5 w-1.5 shrink-0 rounded-full ${
                        c.on === null
                          ? "bg-[rgb(var(--color-text-muted))]"
                          : c.on
                            ? "bg-[#2bd6a0]"
                            : "bg-red-500"
                      }`}
                    />
                    <div className="min-w-0 leading-tight">
                      <div
                        className={`truncate text-[9.5px] ${
                          c.on === null
                            ? "text-[rgb(var(--color-text-muted))]"
                            : c.on
                              ? "text-[#2bd6a0]"
                              : "text-red-400"
                        }`}
                      >
                        {c.name}
                      </div>
                      <div className="truncate text-[8px] text-[rgb(var(--color-text-muted))]">
                        {c.sub}
                      </div>
                    </div>
                  </div>
                ))}
              </div>

              {/* ══ ② 俯视脚点对照 ══
                  灰点 = 板子里那张站姿表算出来的脚点（基准）
                  彩点 = 现在这 18 个滑块值算出来的脚点（正在下发的）
                  两点分开 = 你把它拖离站姿了；连线上的数字是偏差 mm。
                  公式和左边 3D 是同一个 footPoints()，不会两边打架。 */}
              <div className="mb-2.5 rounded-lg border border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] px-2 pb-1 pt-2">
                <div className="mb-0.5 flex items-baseline justify-between px-1">
                  <span className="text-[11.5px] font-medium">脚点对照 · 俯视</span>
                  <span className="text-[9.5px] text-[rgb(var(--color-text-muted))]">
                    灰基准 · 彩当前
                  </span>
                </div>
                <svg viewBox="-265 -265 530 530" className="block w-full">
                  <text
                    x="0"
                    y="-236"
                    textAnchor="middle"
                    fontSize="26"
                    fill="rgb(var(--color-text-muted))"
                  >
                    前
                  </text>
                  {fpBase.length === 6 && (
                    <polygon
                      points={POLY_ORDER.map((k) => `${fpBase[k].x},${fpBase[k].z}`).join(" ")}
                      fill="rgb(var(--color-accent))"
                      fillOpacity={0.06}
                      stroke="rgb(var(--color-border-hover))"
                      strokeWidth={2.5}
                      strokeDasharray="10 7"
                    />
                  )}
                  {/* 基准脚点（灰） */}
                  {fpBase.map((q, k2) => (
                    <circle
                      key={`b${k2}`}
                      cx={q.x}
                      cy={q.z}
                      r={13}
                      fill="rgb(var(--color-text-muted))"
                      opacity={0.45}
                    />
                  ))}
                  {/* 当前脚点（彩）+ 偏差连线 */}
                  {fp.map((q, k2) => {
                    const b = fpBase[k2];
                    const d = b ? Math.hypot(q.x - b.x, q.z - b.z) : 0;
                    const far = d > 3;
                    return (
                      <g key={`c${k2}`}>
                        {far && b && (
                          <line
                            x1={b.x}
                            y1={b.z}
                            x2={q.x}
                            y2={q.z}
                            stroke="#f0b429"
                            strokeWidth={3}
                            opacity={0.8}
                          />
                        )}
                        <circle cx={q.x} cy={q.z} r={14} fill="rgb(var(--color-accent))" />
                        <text
                          x={q.x}
                          y={q.z + 5}
                          textAnchor="middle"
                          fontSize="17"
                          fontWeight="600"
                          fill="#0b0b0f"
                        >
                          {k2 + 1}
                        </text>
                        {far && (
                          <text
                            x={(q.x + (b?.x ?? q.x)) / 2 + 6}
                            y={(q.z + (b?.z ?? q.z)) / 2 - 6}
                            fontSize="17"
                            fill="#f0b429"
                          >
                            {d.toFixed(0)}
                          </text>
                        )}
                      </g>
                    );
                  })}
                </svg>
                <div className="px-1 pb-1 text-[9.5px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                  数字 = 偏离站姿多少 mm。全部归零 = 和板子里的站姿表一致。
                </div>
              </div>

              {/* ══ ②.5 驾驶：不插手柄也能开 ══
                  九宫格 = 前后 + 横移（固件已接 vy → gait_lat）
                  下面是原地转向、机身升降（h → gait_zoff）、站立、步态、急停。 */}
              <div className="mb-2.5 rounded-lg border border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] px-2 pb-2 pt-2">
                <div className="mb-1.5 flex items-baseline justify-between px-1">
                  <span className="text-[11.5px] font-medium">驾驶</span>
                  <span className="text-[9.5px] text-[rgb(var(--color-text-muted))]">
                    按住走 · 松开停
                  </span>
                </div>

                {/* 平移 8 向 */}
                <div className="mx-auto grid w-[168px] grid-cols-3 gap-1">
                  {DIRS.map((d) =>
                    d.k === "stop" ? (
                      <button
                        key={d.k}
                        type="button"
                        title={d.tip}
                        onClick={haltDrive}
                        className="rounded-md border border-[#ef4444]/45 bg-[#ef4444]/10 py-2 text-[13px] leading-none text-[#ef4444] transition hover:bg-[#ef4444]/20"
                      >
                        {d.label}
                      </button>
                    ) : (
                      holdBtn(d.label, d.tip, d, "text-[13px]")
                    ),
                  )}
                </div>

                {/* 原地转向：左 / 停 / 右 */}
                <div className="mx-auto mt-1 grid w-[168px] grid-cols-3 gap-1">
                  {holdBtn("↺", "原地左转", TURNS[0], "text-[14px]")}
                  <button
                    type="button"
                    title="停"
                    onClick={haltDrive}
                    className="rounded-md border border-[#ef4444]/45 bg-[#ef4444]/10 py-2 text-[13px] leading-none text-[#ef4444] transition hover:bg-[#ef4444]/20"
                  >
                    ■
                  </button>
                  {holdBtn("↻", "原地右转", TURNS[1], "text-[14px]")}
                </div>

                {/* 机身升降 + 蹲下 + 站立
                    GAIT_Z_RANGE 现在是 5.0cm，所以按住「降低」到 -30000 约 -4.6cm，
                    想一次蹲到底就用「蹲下」（h 打满 -1.0 = -50mm），再点回站姿。 */}
                <div className="mt-1 grid grid-cols-4 gap-1">
                  {holdBtn("降低", "按住：机身连续下降（到 -4.6cm）", LIFTS[0], "py-1.5 text-[9.5px]")}
                  {holdBtn("抬高", "按住：机身连续上升（到 +4.6cm）", LIFTS[1], "py-1.5 text-[9.5px]")}
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={toggleCrouch}
                    title="蹲到 IK 允许的最大深度（机身降 50mm），再点回站姿；蹲着也能走"
                    className={
                      crouch
                        ? "rounded-md border border-[rgb(var(--color-accent))] bg-[rgb(var(--color-accent))]/15 py-1.5 text-[9.5px] font-medium text-[rgb(var(--color-accent))] transition disabled:opacity-35"
                        : "rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[9.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                    }
                  >
                    {crouch ? "站起" : "蹲下"}
                  </button>
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={() => sendFlag(8)}
                    title="flags bit3：六腿撑到站立位"
                    className="rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[9.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                  >
                    站立撑起
                  </button>
                </div>

                {/* 动作：纯 pad 通道组合出来的，固件不用改 */}
                <div className="mt-1 grid grid-cols-4 gap-1">
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={toggleCircle}
                    title="前进 + 转向同时给，机器人画圆走；再点一下停"
                    className={
                      circle
                        ? "rounded-md border border-[rgb(var(--color-accent))] bg-[rgb(var(--color-accent))]/15 py-1.5 text-[9.5px] font-medium text-[rgb(var(--color-accent))] transition disabled:opacity-35"
                        : "rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[9.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                    }
                  >
                    {circle ? "停止绕圈" : "绕圈走"}
                  </button>
                  <button
                    type="button"
                    disabled={!wsUp || busy !== null}
                    onClick={doNod}
                    title="机身整体上下三次"
                    className="rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[9.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                  >
                    {busy === "点头" ? "点头…" : "点头"}
                  </button>
                  <button
                    type="button"
                    disabled={!wsUp || busy !== null}
                    onClick={doStretch}
                    title="蹲到底憋半秒，再猛撑起来"
                    className="rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[9.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                  >
                    {busy === "伸懒腰" ? "伸懒腰…" : "伸懒腰"}
                  </button>
                  <button
                    type="button"
                    disabled={!wsUp || busy !== null}
                    onClick={doDance}
                    title="24 拍：扭 → 摆 → 正绕 → 反绕 → 收尾颠"
                    className="rounded-md border border-[rgb(var(--color-accent))]/55 bg-[rgb(var(--color-accent))]/10 py-1.5 text-[9.5px] font-medium text-[rgb(var(--color-accent))] transition hover:bg-[rgb(var(--color-accent))]/20 disabled:opacity-35"
                  >
                    {busy === "跳舞" ? "跳舞…" : "跳舞"}
                  </button>
                </div>

                <div className="mt-2 flex items-center gap-2 px-1">
                  <span className="flex-none text-[9.5px] text-[rgb(var(--color-text-muted))]">
                    速度
                  </span>
                  <input
                    type="range"
                    min={20}
                    max={100}
                    step={5}
                    value={spd}
                    onChange={(e) => setSpd(Number(e.target.value))}
                    style={{ accentColor: "rgb(var(--color-accent))" }}
                    className="h-1 min-w-0 flex-1 cursor-pointer"
                  />
                  <span className="w-8 flex-none text-right font-mono text-[10px] text-[rgb(var(--color-text))]">
                    {spd}%
                  </span>
                </div>

                <div className="mt-1.5 grid grid-cols-2 gap-1">
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={() => {
                      const n = gaitMode ? 0 : 1;
                      gaitRef.current = n;
                      setGaitMode(n);
                      sendFlag(2);
                    }}
                    title="flags bit1：三角步态 / 波纹步态"
                    className="rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] py-1.5 text-[10.5px] transition hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                  >
                    {gaitMode ? "波纹步态" : "三角步态"}
                  </button>
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={() => sendFlag(1)}
                    title="flags bit0：急停"
                    className="rounded-md border border-[#ef4444]/45 bg-[#ef4444]/10 py-1.5 text-[10.5px] text-[#ef4444] transition hover:bg-[#ef4444]/20 disabled:opacity-35"
                  >
                    急停
                  </button>
                </div>

                <div className="mt-1.5 px-1 text-[9px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                  平移合成超过步幅上限会自动等比缩，斜着走不会甩腿。升降 ±25mm，站着也能调。
                </div>
              </div>

              {/* ══ ③ 命令面板 ══
                  固件真正支持的几条调试命令都摆出来，点一下发一条，
                  回显统一进下面的日志。危险命令标红。 */}
              <div className="mb-2">
                <div className="mb-1.5 flex items-baseline justify-between px-1">
                  <span className="text-[11.5px] font-medium">命令</span>
                  <span className="text-[9.5px] text-[rgb(var(--color-text-muted))]">
                    {dbgOn ? "调试中" : "待命"}
                  </span>
                </div>
                {CMD_GROUPS.map((g) => (
                  <div key={g.name} className="mb-2">
                    <div className="mb-1 px-1 text-[9px] uppercase tracking-wider text-[rgb(var(--color-text-muted))]">
                      {g.name}
                    </div>
                    <div className="grid grid-cols-2 gap-1">
                      {g.items.map((it) => (
                        <button
                          key={it.k}
                          type="button"
                          disabled={!wsUp}
                          title={it.note}
                          onClick={() => fireCmd(it.label, it.run)}
                          className={`rounded-md border px-1.5 py-1.5 text-[11px] transition disabled:cursor-not-allowed disabled:opacity-35 ${
                            it.warn
                              ? "border-[#ef4444]/45 bg-[#ef4444]/10 text-[#ef4444] hover:bg-[#ef4444]/20"
                              : "border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] text-[rgb(var(--color-text))] hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))]"
                          }`}
                        >
                          {it.label}
                        </button>
                      ))}
                    </div>
                  </div>
                ))}

                {/* 原始命令：JSON 直接甩给 bridge，排查时不用改代码 */}
                <div className="mt-1 flex gap-1">
                  <input
                    value={rawCmd}
                    onChange={(e) => setRawCmd(e.target.value)}
                    onKeyDown={(e) => {
                      if (e.key === "Enter") fireCmd("raw", sendRaw);
                    }}
                    placeholder='{"t":"raw","cmd":7}'
                    spellCheck={false}
                    className="min-w-0 flex-1 rounded-md border border-[rgb(var(--color-border-hover))] bg-[rgb(var(--color-bg-soft))] px-2 py-1.5 font-mono text-[10px] text-[rgb(var(--color-text))] outline-none placeholder:text-[rgb(var(--color-text-muted))]"
                  />
                  <button
                    type="button"
                    disabled={!wsUp}
                    onClick={() => fireCmd("raw", sendRaw)}
                    className="flex-none rounded-md border border-[rgb(var(--color-border-hover))] px-2.5 py-1.5 text-[11px] hover:border-[rgb(var(--color-accent))] hover:text-[rgb(var(--color-accent))] disabled:opacity-35"
                  >
                    发送
                  </button>
                </div>
              </div>

              {/* ══ ④ 回显（最近 5 条）══ */}
              <div className="rounded-lg border border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] px-2 py-1.5">
                <div className="mb-1 flex items-baseline justify-between">
                  <span className="text-[10px] text-[rgb(var(--color-text-muted))]">回显</span>
                  <button
                    type="button"
                    onClick={() => setLog([])}
                    className="text-[9.5px] text-[rgb(var(--color-text-muted))] hover:text-[rgb(var(--color-accent))]"
                  >
                    清空
                  </button>
                </div>
                <div className="max-h-24 space-y-0.5 overflow-y-auto font-mono text-[9.5px] leading-relaxed">
                  {log.length === 0 ? (
                    <div className="text-[rgb(var(--color-text-muted))]">—</div>
                  ) : (
                    log.slice(-5).map((ln, k) => (
                      <div
                        key={k}
                        className={
                          ln.startsWith("✗")
                            ? "text-[#ef4444]"
                            : ln.startsWith("✓")
                              ? "text-[#2bd6a0]"
                              : "text-[rgb(var(--color-text-muted))]"
                        }
                      >
                        {ln}
                      </div>
                    ))
                  )}
                </div>
              </div>

              <div className="mt-2.5 border-t border-[rgb(var(--color-border))] px-1 pt-2 text-[9.5px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                <div>
                  左摇杆 <b className="text-[rgb(var(--color-text))]">前后 / 横移</b>
                </div>
                <div>
                  右摇杆 <b className="text-[rgb(var(--color-text))]">转向 / 升降</b>
                </div>
                <div>
                  <b className="text-[rgb(var(--color-text))]">LB</b> 换步态 ·{" "}
                  <b className="text-[rgb(var(--color-text))]">A</b> 急停 ·{" "}
                  <b className="text-[rgb(var(--color-text))]">Back</b> 高度回中
                </div>
                <div className="mt-1 opacity-70">没手柄时：WASD 平移 · QE 转向 · R/F 升降</div>
              </div>
            </>
          ) : (
            <>
              {/* ── 连接状态 ── */}
              <div
                className={`mb-3 flex items-center gap-2 rounded-lg border px-2.5 py-2 text-[11px] ${
                  !wsUp
                    ? "border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] text-[rgb(var(--color-text-muted))]"
                    : link && link.board
                      ? "border-[#2bd6a0]/40 bg-[#2bd6a0]/10 text-[#2bd6a0]"
                      : link && link.serial
                        ? "border-[#f0b429]/40 bg-[#f0b429]/10 text-[#f0b429]"
                        : "border-[#ef4444]/40 bg-[#ef4444]/10 text-[#ef4444]"
                }`}
              >
                <span
                  className={`h-1.5 w-1.5 flex-none rounded-full ${
                    !wsUp
                      ? "bg-[rgb(var(--color-text-muted))]"
                      : link && link.board
                        ? "bg-[#2bd6a0]"
                        : link && link.serial
                          ? "bg-[#f0b429]"
                          : "bg-[#ef4444]"
                  }`}
                />
                <span className="flex-1 truncate">
                  {!wsUp
                    ? "未连接 127.0.0.1:" + wsPort
                    : !link
                      ? "bridge 已连 · 等串口状态"
                      : !link.serial
                        ? "bridge 已连 · 串口没打开"
                        : !link.board
                          ? `板子无响应 ${(link.age / 1000).toFixed(1)}s`
                          : `已连 ${link.port} · 板子在线`}
                </span>
                {dbgOn && (
                  <em className="not-italic rounded bg-[#2bd6a0]/20 px-1.5 py-0.5 text-[10px]">
                    调试中
                  </em>
                )}
              </div>

              {/* ── 全站起 ── */}
              <button
                type="button"
                onClick={doAll90}
                disabled={!wsUp}
                className="mb-3 w-full rounded-lg border border-[#c084fc]/50 bg-[#c084fc]/15 px-3 py-2.5 text-[12.5px] font-medium text-[#c084fc] transition hover:bg-[#c084fc]/25 disabled:cursor-not-allowed disabled:opacity-40"
              >
                站起来 · 回到站立位
              </button>

              {/* ── 存站姿：把当前 18 路摆正的位置记为站立位，写进板子 Flash ──
                  站立位不再信 IK 的抄来几何（腿2/腿5 的 Y0=25.5 对不上实机），
                  改成"人摆好一次就存一次"。哪条腿歪就用滑块单独调那条再存。 */}
              <button
                type="button"
                onClick={doSaveStand}
                disabled={!wsUp}
                className="mb-3 w-full rounded-lg border border-emerald-500/50 bg-emerald-500/15 px-3 py-2.5 text-[12.5px] font-medium text-emerald-400 transition hover:bg-emerald-500/25 disabled:cursor-not-allowed disabled:opacity-40"
              >
                存为站姿 · 记住当前 18 路
              </button>

              {/* ── 下发全部（当前 18 个角度一键推给固件）── */}
              <button
                type="button"
                onClick={doPushAll}
                disabled={!wsUp}
                className="mb-3 w-full rounded-lg border border-[#0ea5e9]/50 bg-[#0ea5e9]/15 px-3 py-2.5 text-[12.5px] font-medium text-[#0ea5e9] transition hover:bg-[#0ea5e9]/25 disabled:cursor-not-allowed disabled:opacity-40"
              >
                下发全部 · 当前 18 个角度
              </button>

              {/* ── 6 条腿 ── */}
              <div className="mb-1 px-1 text-[10px] text-[rgb(var(--color-text-muted))]">
                选一条腿（编号按固件 1~6，点了看哪条动）
              </div>
              <div className="mb-3 grid grid-cols-3 gap-1.5">
                {LEGS.map((leg) => (
                  <button
                    key={leg.idx}
                    type="button"
                    onClick={() => setSelLeg(leg.idx)}
                    className={`rounded-lg border px-1 py-1.5 text-[11px] transition ${
                      selLeg === leg.idx
                        ? "border-[rgb(var(--color-accent))] bg-[rgb(var(--color-accent))]/15 font-medium text-[rgb(var(--color-accent))]"
                        : "border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] text-[rgb(var(--color-text-muted))] hover:border-[rgb(var(--color-border-hover))]"
                    }`}
                  >
                    腿{leg.idx + 1}
                    <span className="ml-0.5 opacity-60">{leg.name}</span>
                  </button>
                ))}
              </div>

              {/* ── 选中腿的三个舵机 ── */}
              <div className="mb-2 flex items-center justify-between px-1 text-[11px]">
                <span className="text-[rgb(var(--color-text-muted))]">
                  腿{selLeg + 1} · {LEGS[selLeg].name}
                </span>
                <span className="font-mono text-[10px] text-[rgb(var(--color-accent))]">
                  #{selLeg * 3}~{selLeg * 3 + 2}
                </span>
              </div>

              {JOINTS.map((j, ji) => (
                <div
                  key={j}
                  className="mb-2 rounded-lg border border-[rgb(var(--color-border))] bg-[rgb(var(--color-bg-mute))] px-2 py-1.5"
                >
                  <div className="mb-1 flex items-center justify-between text-[10px]">
                    <span className="font-mono text-[rgb(var(--color-text-muted))]">
                      {j} <span className="opacity-60">{JOINT_CN[ji]}</span>
                    </span>
                    <span className="font-mono tabular-nums text-[rgb(var(--color-text))]">
                      {deg[selLeg][ji]}°
                    </span>
                  </div>
                  <input
                    type="range"
                    min={0}
                    max={270}
                    step={1}
                    value={deg[selLeg][ji]}
                    onChange={(e) => setOne(selLeg, ji, Number(e.target.value))}
                    className="h-1 w-full cursor-pointer appearance-none rounded bg-[rgb(var(--color-border))] accent-[rgb(var(--color-accent))]"
                  />
                  <div className="mt-1 flex gap-1">
                    {[0, 45, 90, 135, 180, 225, 270].map((v) => (
                      <button
                        key={v}
                        type="button"
                        onClick={() => setOne(selLeg, ji, v)}
                        className={`flex-1 rounded border px-1 py-0.5 font-mono text-[9.5px] transition ${
                          deg[selLeg][ji] === v
                            ? "border-[rgb(var(--color-accent))] bg-[rgb(var(--color-accent))]/20 text-[rgb(var(--color-accent))]"
                            : "border-[rgb(var(--color-border))] text-[rgb(var(--color-text-muted))] hover:border-[rgb(var(--color-border-hover))]"
                        }`}
                      >
                        {v}
                      </button>
                    ))}
                  </div>
                </div>
              ))}

              {/* ── 逐颗标定（固件 DBG_CAL）── */}
              <div className="mb-2 mt-3 rounded-lg border border-[#c084fc]/40 bg-[#c084fc]/10 px-2 py-2">
                <div className="mb-1.5 flex items-center justify-between">
                  <span className="text-[10.5px] font-semibold text-[#c084fc]">逐颗标定</span>
                  <span className="font-mono text-[10px] text-[rgb(var(--color-text-muted))]">
                    id #{selLeg * 3 + calJi}
                  </span>
                </div>

                {/* 选关节 */}
                <div className="mb-1.5 flex gap-1">
                  {JOINT_CN.map((cn, ji) => (
                    <button
                      key={ji}
                      type="button"
                      onClick={() => setCalJi(ji)}
                      className={`flex-1 rounded border px-1 py-1 text-[10px] transition ${
                        calJi === ji
                          ? "border-[#c084fc] bg-[#c084fc]/20 font-medium text-[#c084fc]"
                          : "border-[rgb(var(--color-border))] text-[rgb(var(--color-text-muted))] hover:border-[#c084fc]/50"
                      }`}
                    >
                      {cn}
                    </button>
                  ))}
                </div>

                {/* 当前偏移量 —— 标定调的就是这个数，不是 tick */}
                {(() => {
                  const c = cal[selLeg * 3 + calJi];
                  return (
                    <div className="mb-1 flex items-center justify-between rounded border border-[#c084fc]/30 bg-[#c084fc]/[0.07] px-2 py-1">
                      <span className="text-[9.5px] text-[rgb(var(--color-text-muted))]">偏移量 off</span>
                      <div className="flex items-baseline gap-2 font-mono leading-none">
                        <span className="text-[13px] font-semibold text-[#c084fc]">
                          {c ? (c.off > 0 ? `+${c.off}` : c.off) : "—"}
                        </span>
                        <span className="text-[9px] text-[rgb(var(--color-text-muted))]">
                          tick {c?.cur ?? "—"}
                        </span>
                      </div>
                    </div>
                  );
                })()}

                {/* 偏移微调：改的是 off，固件会立刻按 90° 重新输出 */}
                <div className="mb-1.5 grid grid-cols-6 gap-1">
                  {(
                    [
                      ["-10", 6],
                      ["-5", 4],
                      ["-1", 3],
                      ["+1", 2],
                      ["+5", 1],
                      ["+10", 5],
                    ] as const
                  ).map(([txt, sub]) => (
                    <button
                      key={sub}
                      type="button"
                      onClick={() => sendCal(calJi, sub)}
                      disabled={!wsUp}
                      className="rounded border border-[rgb(var(--color-border))] py-1 font-mono text-[10.5px] text-[rgb(var(--color-text))] transition hover:border-[#c084fc] hover:text-[#c084fc] disabled:opacity-40"
                    >
                      {txt}
                    </button>
                  ))}
                </div>

                {/* 单颗操作 */}
                <div className="mb-1.5 grid grid-cols-3 gap-1">
                  {(
                    [
                      ["反向 dir", 13],
                      ["清零本颗", 11],
                      ["标定姿态", 10],
                    ] as const
                  ).map(([txt, sub]) => (
                    <button
                      key={sub}
                      type="button"
                      onClick={() => sendCal(calJi, sub)}
                      disabled={!wsUp}
                      className="rounded border border-[#c084fc]/40 py-1 text-[10px] text-[#c084fc] transition hover:bg-[#c084fc]/15 disabled:opacity-40"
                    >
                      {txt}
                    </button>
                  ))}
                </div>

                {/* 全局 */}
                <div className="grid grid-cols-4 gap-1">
                  {(
                    [
                      ["存Flash", 22],
                      ["读回", 24],
                      ["打印全", 23],
                      ["恢默认", 25],
                    ] as const
                  ).map(([txt, sub]) => (
                    <button
                      key={sub}
                      type="button"
                      onClick={() => sendCal(calJi, sub)}
                      disabled={!wsUp}
                      className="rounded border border-[rgb(var(--color-border))] py-1 text-[9.5px] text-[rgb(var(--color-text-muted))] transition hover:border-[rgb(var(--color-border-hover))] disabled:opacity-40"
                    >
                      {txt}
                    </button>
                  ))}
                </div>

                <div className="mt-1.5 text-[9.5px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                  流程：点「标定姿态」让 18 颗都摆到 90° → 用 ± 把这颗调到机械中立
                  （髋平行机身 / 大腿水平 / 小腿竖直）→ 一颗颗调完 → 「存Flash」。
                  偏移上限 ±100 tick，超了固件会夹住。
                </div>
              </div>

              {/* ── 标定状态：18 颗的偏移量 ── */}
              <div className="mb-2 mt-2 rounded-lg border border-[rgb(var(--color-border))] px-2 py-2">
                <div className="mb-1 flex items-center justify-between">
                  <span className="text-[10.5px] font-semibold text-[rgb(var(--color-text))]">
                    标定状态
                  </span>
                  <button
                    type="button"
                    onClick={() => setCalAll((v) => !v)}
                    className="rounded border border-[rgb(var(--color-border))] px-1.5 py-0.5 text-[9.5px] text-[rgb(var(--color-text-muted))] transition hover:border-[#c084fc]/60 hover:text-[#c084fc]"
                  >
                    {calAll ? "只看本腿" : "全部 18 颗"}
                  </button>
                </div>

                <div className="max-h-[220px] overflow-y-auto">
                  <table className="w-full border-collapse font-mono text-[9.5px]">
                    <thead className="sticky top-0 bg-[rgb(var(--color-bg))]">
                      <tr className="text-[rgb(var(--color-text-muted))]">
                        <th className="py-0.5 text-left font-normal">id</th>
                        <th className="py-0.5 text-left font-normal">关节</th>
                        <th className="py-0.5 text-right font-normal">off</th>
                        <th className="py-0.5 text-right font-normal">tick</th>
                        <th className="py-0.5 text-center font-normal">dir</th>
                        <th className="py-0.5 text-center font-normal">状态</th>
                      </tr>
                    </thead>
                    <tbody className="text-[rgb(var(--color-text))]">
                      {(calAll
                        ? cal.map((_, i) => i)
                        : [0, 1, 2].map((j) => selLeg * 3 + j)
                      ).map((id) => {
                        const c = cal[id];
                        return (
                          <tr
                            key={id}
                            className={`border-t border-[rgb(var(--color-border))]/40 ${
                              id === selLeg * 3 + calJi ? "bg-[#c084fc]/10" : ""
                            }`}
                          >
                            <td className="py-[3px] text-[rgb(var(--color-text-muted))]">{id}</td>
                            <td className="whitespace-nowrap py-[3px]">
                              {LEG_CN[Math.floor(id / 3)]}
                              {JOINT_CN[id % 3]}
                            </td>
                            <td className="py-[3px] text-right">
                              {c ? (c.off > 0 ? `+${c.off}` : c.off) : "—"}
                            </td>
                            <td className="py-[3px] text-right text-[rgb(var(--color-text-muted))]">
                              {c ? c.cur : "—"}
                            </td>
                            <td className="py-[3px] text-center text-[rgb(var(--color-text-muted))]">
                              {c ? c.dir : "—"}
                            </td>
                            <td className="py-[3px] text-center">
                              {!c ? (
                                <span className="text-[rgb(var(--color-text-muted))]">未读</span>
                              ) : c.off === 0 ? (
                                <span className="text-[rgb(var(--color-text-muted))]">出厂</span>
                              ) : (
                                <span className="text-[#4ade80]">已调</span>
                              )}
                            </td>
                          </tr>
                        );
                      })}
                    </tbody>
                  </table>
                </div>

                <div className="mt-1 text-[9px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                  出厂 = off 还是 0；已调 = 这颗有偏移量。tick 是设备回读的当前脉宽值，
                  存 Flash 之后点「读回」核对。
              </div>
              </div>

              <button
                type="button"
                onClick={doStop}
                disabled={!wsUp}
                className="mt-3 w-full rounded-lg border border-[#ff6b6b]/60 bg-[#ff6b6b]/10 px-3 py-2 text-xs font-bold tracking-wide text-[#ff6b6b] transition hover:bg-[#ff6b6b]/20 active:scale-[0.985] disabled:opacity-40"
              >
                {halted ? "已停止 · 点任意舵机恢复" : "■ 停止 · 所有舵机停在当前位置"}
              </button>

              <div className="mt-3 flex gap-1.5">
                <button
                  type="button"
                  onClick={() => [0, 1, 2].forEach((ji) => setOne(selLeg, ji, 90))}
                  className="flex-1 rounded-lg border border-[rgb(var(--color-border))] px-2 py-1.5 text-[11px] text-[rgb(var(--color-text-muted))] transition hover:border-[rgb(var(--color-border-hover))]"
                >
                  本腿归 90°
                </button>
                <button
                  type="button"
                  onClick={doExit}
                  disabled={!wsUp}
                  className="flex-1 rounded-lg border border-[#ff6b6b]/40 px-2 py-1.5 text-[11px] text-[#ff6b6b] transition hover:bg-[#ff6b6b]/10 disabled:opacity-40"
                >
                  退出调试
                </button>
              </div>

              <p className="mt-3 border-t border-[rgb(var(--color-border))] pt-2 px-1 text-[10px] leading-relaxed text-[rgb(var(--color-text-muted))]">
                调试时固件<span className="text-[rgb(var(--color-text))]">绕过 IK</span>
                直接写舵机角，步态和手柄自动停发。25 秒没新命令，串口自动还给手柄。
                <br />
                先跑一遍{" "}
                <code className="rounded bg-[rgb(var(--color-bg-mute))] px-1 font-mono">
                  python pc_pad_bridge.py --serial auto
                </code>
              </p>

              <div className="mt-3 rounded-lg border border-[rgb(var(--color-border))] bg-black/40 p-2">
                <div className="mb-1 flex items-center justify-between px-1">
                  <span className="text-[10px] font-semibold tracking-wide text-[rgb(var(--color-text-muted))]">
                    串口数据
                  </span>
                  <button
                    type="button"
                    onClick={() => setLog([])}
                    className="text-[10px] text-[rgb(var(--color-text-muted))] transition hover:text-[#ff6b6b]"
                  >
                    清空
                  </button>
                </div>
                <div
                  ref={logRef}
                  className="h-40 overflow-auto font-mono text-[10px] leading-[1.55] text-[#7ee787]"
                >
                  {log.length === 0 ? (
                    <div className="text-[rgb(var(--color-text-muted))]">等待串口数据…</div>
                  ) : (
                    log.map((ln, i) => (
                      <div key={i} className="whitespace-pre">{ln}</div>
                    ))
                  )}
                </div>
              </div>
            </>
          )}
        </aside>
      </div>

      <p className="mt-3 text-[11px] leading-relaxed text-[rgb(var(--color-text-muted))]">
        腿长参数写在 <code className="rounded bg-[rgb(var(--color-bg-soft))] px-1 py-0.5 font-mono">lib/hexapod-scene.ts</code> 的
        <code className="mx-1 rounded bg-[rgb(var(--color-bg-soft))] px-1 py-0.5 font-mono">CFG</code>
        —— coxa 51 / femur 65 / tibia 121 mm，机身 188 × 104 mm，6 个髋关节坐标取自
        <code className="mx-1 rounded bg-[rgb(var(--color-bg-soft))] px-1 py-0.5 font-mono">Hexapod.ino</code>
        的 <code className="font-mono">COXA_LENGTH / FEMUR_LENGTH / TIBIA_LENGTH / BODY_X / BODY_Y</code>，
        外形尺寸来自 <code className="font-mono">*.stl</code> 实测。改一个数，模型和角度表全跟着变。
        当前步态是相位表 + 正弦抬腿的简化算法，不是解析 IK。
      </p>
    </div>
  );
}
