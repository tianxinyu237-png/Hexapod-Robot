import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "六足机器人 · 调试台",
  description:
    "18 自由度六足机器人本机调试台：手柄实时驱动、三角步态、18 个舵机角度读数，参数与真机一致。",
};

export default function RootLayout({
  children,
}: {
  children: React.ReactNode;
}) {
  return (
    <html lang="zh-CN" className="dark">
      <body>{children}</body>
    </html>
  );
}
