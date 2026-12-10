# -*- coding: utf-8 -*-
"""
垛口监测项目 一键部署到 GitHub（全自动）
流程：设备授权（浏览器输码）→ 创建公开仓库 → 推送 → 验证文件数
用法：python 部署GitHub.py [仓库名]    （默认 dock-monitor）
"""
import json
import os
import subprocess
import sys
import time
import webbrowser
import urllib.request
import urllib.parse

try:  # 防止 GBK 控制台打印中文报错
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

CLIENT_ID = "178c6fc778ccc68e1d6a"  # GitHub CLI 官方 OAuth App（设备授权）
PROXY = "http://127.0.0.1:7897"

REPO = sys.argv[1] if len(sys.argv) > 1 else "dock-monitor"
ROOT = os.path.dirname(os.path.abspath(__file__))


def http(method, url, token=None, data=None, timeout=15):
    """带代理回退的 HTTP 请求，返回 dict"""
    body = urllib.parse.urlencode(data).encode() if data else None
    headers = {"Accept": "application/json", "User-Agent": "dock-deploy"}
    if token:
        headers["Authorization"] = "Bearer " + token
    last_err = None
    for use_proxy in (True, False):  # 先走本地代理，失败再直连
        try:
            handlers = []
            if use_proxy:
                handlers.append(urllib.request.ProxyHandler(
                    {"http": PROXY, "https": PROXY}))
            else:
                handlers.append(urllib.request.ProxyHandler({}))
            opener = urllib.request.build_opener(*handlers)
            req = urllib.request.Request(url, data=body, headers=headers, method=method)
            with opener.open(req, timeout=timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read().decode("utf-8"))
            except Exception:
                return {"http_error": e.code}
        except Exception as e:
            last_err = e
            continue
    raise RuntimeError("网络请求失败: %s" % last_err)


def run(cmd, **kw):
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True,
                          encoding="utf-8", errors="replace", **kw)


def main():
    print("=" * 46)
    print("  垛口监测 -> GitHub 一键部署")
    print("=" * 46)

    # ---------- 1. 设备授权 ----------
    r = http("POST", "https://github.com/login/device/code",
             data={"client_id": CLIENT_ID, "scope": "repo"})
    if "user_code" not in r:
        print("[失败] 无法获取授权码: %s" % r)
        input("按回车退出...")
        return 1
    code = r["user_code"]
    deadline = time.time() + r.get("expires_in", 900)
    print()
    print("  第 1 步: 打开网页  %s" % r["verification_uri"])
    print("  第 2 步: 输入这个码  %s" % code)
    print("  第 3 步: 点 Authorize 授权（15分钟内有效）")
    print()
    try:
        webbrowser.open(r["verification_uri"])
    except Exception:
        pass

    # ---------- 2. 轮询拿 token ----------
    token = None
    interval = r.get("interval", 5)
    print("[等待你在浏览器完成授权...]")
    while time.time() < deadline:
        time.sleep(interval)
        resp = http("POST", "https://github.com/login/oauth/access_token",
                    data={"client_id": CLIENT_ID, "device_code": r["device_code"],
                          "grant_type": "urn:ietf:params:oauth:grant-type:device_code"})
        if resp.get("access_token"):
            token = resp["access_token"]
            break
        err = resp.get("error", "")
        if err == "slow_down":
            interval += 5
        elif err in ("expired_token", "access_denied"):
            print("[失败] 授权未完成(%s)，重新运行本脚本会生成新码" % err)
            input("按回车退出...")
            return 1
        else:
            print("[等待授权中]")

    if not token:
        print("[失败] 超时，重新运行本脚本会生成新码")
        input("按回车退出...")
        return 1
    print("[OK] 授权成功")

    # ---------- 3. 获取账号 ----------
    me = http("GET", "https://api.github.com/user", token=token)
    login = me.get("login")
    if not login:
        print("[失败] 获取账号信息失败: %s" % me)
        input("按回车退出...")
        return 1
    print("[OK] GitHub 账号: %s" % login)

    # ---------- 4. 本地提交（如未提交过） ----------
    if not os.path.isdir(os.path.join(ROOT, ".git")):
        run(["git", "init"])
        run(["git", "branch", "-M", "main"])
    if not run(["git", "diff", "--quiet", "HEAD"]).returncode == 0 or \
       run(["git", "status", "--porcelain"]).stdout.strip():
        run(["git", "add", "-A"])
        run(["git", "commit", "-m", "垛口车辆到离场监测系统 v2.0"])
    run(["git", "branch", "-M", "main"])
    # 提交作者用 GitHub noreply 邮箱，避免泄露真实邮箱
    run(["git", "config", "user.name", login])
    run(["git", "config", "user.email",
         "%s@users.noreply.github.com" % me.get("id", 0)])
    run(["git", "commit", "--amend", "--no-edit", "--reset-author"]) \
        if run(["git", "log", "-1", "--format=%ae"]).stdout.strip() \
           != "%s@users.noreply.github.com" % me.get("id", 0) else None

    # ---------- 5. 创建公开仓库（已存在则跳过） ----------
    cr = http("POST", "https://api.github.com/user/repos", token=token,
              data={"name": REPO, "private": False,
                    "description": "垛口车辆到离场监测系统：ESP32 + HLK-LD2410C 毫米波雷达 + MQTT + 网页看板"})
    if cr.get("full_name"):
        print("[OK] 仓库已创建: %s" % cr["html_url"])
    elif cr.get("errors") and "already exists" in str(cr["errors"]):
        print("[OK] 仓库已存在，直接推送")
    else:
        print("[警告] 创建仓库返回: %s（尝试直接推送）" % str(cr)[:120])

    # ---------- 6. 推送 ----------
    url = "https://x-access-token:%s@github.com/%s/%s.git" % (token, login, REPO)
    p = run(["git", "push", "-u", url, "main:main"])
    print(p.stdout.strip() or p.stderr.strip())
    if p.returncode != 0:
        print("[失败] 推送未成功，请把上面的报错发给 AI 处理")
        input("按回车退出...")
        return 1
    print("[OK] 推送完成")

    # ---------- 7. 验证 ----------
    time.sleep(3)
    cnt = 0
    page = 1
    while True:
        tree = http("GET", "https://api.github.com/repos/%s/%s/git/trees/main?recursive=1&per_page=100&page=%d"
                    % (login, REPO, page), token=token)
        items = tree.get("tree", [])
        cnt += sum(1 for t in items if t.get("type") == "blob")
        if len(items) < 100:
            break
        page += 1
    total = len(run(["git", "ls-files"]).stdout.strip().splitlines())
    print("[验证] 远端文件数 %d / 本地 %d" % (cnt, total))
    print()
    print("=" * 46)
    print("  部署完成! 仓库地址:")
    print("  https://github.com/%s/%s" % (login, REPO))
    print("=" * 46)
    input("按回车退出...")
    return 0


if __name__ == "__main__":
    sys.exit(main())
