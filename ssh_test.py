#!/usr/bin/env python3
"""SSH 测试脚本

凭据通过环境变量提供，不要写进代码：
  X86_HOST / X86_USER / X86_PASSWORD     主控机（默认 192.168.3.192 / ubuntu）
  ORIN_HOST / ORIN_USER / ORIN_PASSWORD  Orin（默认 192.168.3.193 / nvidia）
"""
import os, subprocess

def ssh(host, user, pw, cmd="echo ok"):
    """使用 sshpass 通过 SSH 执行命令"""
    result = subprocess.run(
        ["sshpass", "-p", pw, "ssh",
         "-o", "StrictHostKeyChecking=no",
         "-o", "PreferredAuthentications=password",
         "-o", "PubkeyAuthentication=no",
         "-o", "ConnectTimeout=5",
         f"{user}@{host}", cmd],
        capture_output=True, text=True, timeout=15
    )
    print(f"stdout: {result.stdout}")
    if result.stderr:
        print(f"stderr: {result.stderr}")
    print(f"returncode: {result.returncode}")

if __name__ == "__main__":
    x86_host = os.environ.get("X86_HOST", "192.168.3.192")
    x86_user = os.environ.get("X86_USER", "ubuntu")
    x86_pw = os.environ.get("X86_PASSWORD", "")

    orin_host = os.environ.get("ORIN_HOST", "192.168.3.193")
    orin_user = os.environ.get("ORIN_USER", "nvidia")
    orin_pw = os.environ.get("ORIN_PASSWORD", "")

    print(f"=== X86 ({x86_host}) ===")
    ssh(x86_host, x86_user, x86_pw)
    print()
    print(f"=== Orin ({orin_host}) ===")
    ssh(orin_host, orin_user, orin_pw)
