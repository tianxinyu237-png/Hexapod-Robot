/** @type {import('next').NextConfig} */
const nextConfig = {
  // ★ M5：纯静态导出。出货不能要求用户装 Node、跑 npm run dev，
  //   所以整站打成 out/ 里的静态文件，由 Python 那边的 launcher 直接托管。
  output: "export",
  images: { unoptimized: true },
  // 目录式输出（out/index.html、out/xxx/index.html），
  // Python 端用 SimpleHTTPRequestHandler 就能直接吃，不用配重写规则。
  trailingSlash: true,

  // ★ 输出目录用 dist 而不是默认的 out。
  //   原因：那台机器上 out/ 被某个内核句柄钉住（删不掉也改不了名），
  //   Next 的 build 会先 rimraf(out) 再重建，撞上去就 EBUSY。
  //   Next 内部逻辑（build/index.js:380）是：distDir 不是默认值时，
  //   导出产物就落到 distDir —— 所以在这里换名即可绕开，中间产物仍在 .next。
  distDir: "dist",
};

export default nextConfig;
