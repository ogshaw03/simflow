# -*- coding: utf-8 -*-
"""SIMFLOW のインストーラー。

このファイルを Maya 2025 のビューポートにドラッグ＆ドロップしてください。

ドロップすると「SIMFLOW のインストール」の画面が出ます。
* GitHub（https://github.com/ogshaw03/simflow）にあるバージョンの一覧から、入れるバージョンを選べます
  （新しいものも古いものも選べます）。選んだバージョンは <ユーザーの Maya フォルダ>/simflow/versions/ にダウンロードします。
* このファイルの隣に simflow フォルダがあるときは、そのフォルダをそのまま使うこともできます（インターネットなし）。

インストールでは、次のことをします。
1. Maya のモジュールファイル <ユーザーの Maya フォルダ>/modules/simflow.mod を作ります。
   これで Maya を再起動しても simflow が読み込めます（ドッキングした SIMFLOW パネルの復元にも必要です）。
2. 今開いているシェルフに「SIMFLOW」ボタンを追加します。
3. SIMFLOW を開きます（開いていた SIMFLOW は閉じて、選んだバージョンで開き直します）。

SIMFLOW の右上の ⋮ →「バージョン...」からも、同じ画面を開けます。
"""
from __future__ import annotations

import json
import os
import re
import shutil
import sys
import urllib.parse
import urllib.request

TOOL = "SIMFLOW"
DOC_TAG = "SIMFLOW"
MOD_NAME = "simflow.mod"
HERE = os.path.dirname(os.path.abspath(__file__)).replace("\\", "/")
GITHUB_REPO = "ogshaw03/simflow"
GITHUB_BRANCH = "main"
API = "https://api.github.com/repos/" + GITHUB_REPO
RAW = "https://raw.githubusercontent.com/%s/%s/" % (GITHUB_REPO, GITHUB_BRANCH)
TIMEOUT = 20

LAUNCH = '''import sys
_p = r"{root}"
if _p not in sys.path:
    sys.path.append(_p)
import simflow
simflow.show()
'''


# ---------------------------------------------------------------------------
# versions
# ---------------------------------------------------------------------------
def version_of(root):
    """__version__ of the simflow folder under ``root`` (None when there is none)."""
    try:
        with open(os.path.join(root, "simflow", "__init__.py"), encoding="utf-8") as f:
            for line in f:
                if line.startswith("__version__"):
                    return line.split("=")[1].strip().strip("\"'")
    except OSError:
        pass
    return None


def version_key(v):
    return tuple(int(x) for x in re.findall(r"\d+", v or ""))


def is_dev(root):
    """The development source (the release folders have no tests)."""
    return os.path.isdir(os.path.join(root, "simflow", "tests"))


def _get(url):
    req = urllib.request.Request(url, headers={"User-Agent": "SIMFLOW-installer",
                                               "Accept": "application/vnd.github+json"})
    with urllib.request.urlopen(req, timeout=TIMEOUT) as r:
        return r.read()


def remote_versions():
    """Versions on GitHub, newest first: the release folders v<version>/."""
    items = json.loads(_get(API + "/contents/?ref=" + GITHUB_BRANCH).decode("utf-8"))
    vers = [d["name"][1:] for d in items if d.get("type") == "dir" and re.match(r"^v\d+(\.\d+)*$", d.get("name", ""))]
    return sorted(vers, key=version_key, reverse=True)


def releases():
    """{version: {"body", "name", "date"}} of the GitHub release pages
    (empty when none / offline).  date: "YYYY-MM-DD" of publication."""
    try:
        rels = json.loads(_get(API + "/releases?per_page=100").decode("utf-8"))
    except Exception:
        return {}
    out = {}
    for r in rels:
        tag = r.get("tag_name") or ""
        if tag and not r.get("draft"):
            out[tag.lstrip("v")] = {"body": (r.get("body") or "").strip(), "name": r.get("name") or "",
                                    "date": (r.get("published_at") or "")[:10]}
    return out


def release_notes():
    """{version: text} from the GitHub release pages (empty when none / offline)."""
    return {v: d["body"] for v, d in releases().items()}


# ---------------------------------------------------------------------------
# change notes, shown like the GitHub release page (no Qt here: plain HTML)
# ---------------------------------------------------------------------------
MUTED = "#8b949e"
LINK = "#58a6ff"
BADGE = "background-color:#238636; color:#ffffff; font-weight:bold"
_BULLET = re.compile(r"^(\s*)[-*+]\s+(.*)$")
_HEADING = re.compile(r"^(#{1,6})\s+(.*?)\s*#*\s*$")
_TITLE = re.compile(r"^\S+\s+v\d+(\.\d+)*$")
_MDLINK = re.compile(r"\[([^\]]+)\]\((https?://[^)\s]+)\)")
_URL = re.compile(r"https?://[^\s<>()（）「」、。]+")


def _inline(text):
    """One line of Markdown to HTML: `code`, **bold**, [links](url), bare URLs."""
    import html
    keep = []

    def hold(s):
        keep.append(s)
        return "\x00%d\x00" % (len(keep) - 1)
    text = re.sub(r"`([^`]+)`", lambda m: hold('<code style="background-color:#3b3f45">&nbsp;%s&nbsp;</code>'
                                                % html.escape(m.group(1), quote=False)), text)
    text = _MDLINK.sub(lambda m: hold('<a href="%s" style="color:%s">%s</a>'
                                      % (html.escape(m.group(2)), LINK, html.escape(m.group(1), quote=False))), text)
    text = _URL.sub(lambda m: hold('<a href="%s" style="color:%s">%s</a>'
                                   % (html.escape(m.group(0)), LINK, html.escape(m.group(0), quote=False))), text)
    text = html.escape(text, quote=False)
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    return re.sub("\x00(\\d+)\x00", lambda m: keep[int(m.group(1))], text)


def _blocks(text, skip_title=False):
    """The notes as blocks: ("h", level, text), ("p", [lines]), ("ul", items)
    with items [text, [child texts]].  Besides Markdown, the plain form of
    the older notes is read: 「変更点」 and a short line right above a list
    are headings."""
    lines = (text or "").replace("\r\n", "\n").split("\n")
    out = []
    i, first = 0, True
    while i < len(lines):
        line = lines[i].rstrip()
        if not line.strip():
            i += 1
            continue
        if first and skip_title and _TITLE.match(line.strip()):      # 「SIMFLOW v0.1.5」: the title shows it
            first = False
            i += 1
            continue
        first = False
        m = _HEADING.match(line)
        b = _BULLET.match(line)
        if m:
            out.append(("h", len(m.group(1)), m.group(2)))
            i += 1
        elif b:
            items = []
            while i < len(lines):
                cur = lines[i].rstrip()
                b = _BULLET.match(cur)
                if b and (len(b.group(1)) < 2 or not items):
                    items.append([b.group(2), []])
                elif b:
                    items[-1][1].append(b.group(2))
                elif cur.strip() and cur[:1].isspace():                # a wrapped line of the item above
                    if items[-1][1]:
                        items[-1][1][-1] += "\n" + cur.strip()
                    else:
                        items[-1][0] += "\n" + cur.strip()
                else:
                    break
                i += 1
            out.append(("ul", items))
        else:
            nxt = next((l for l in lines[i + 1:] if l.strip()), "")
            if line.strip() == "変更点":
                out.append(("h", 2, line.strip()))
                i += 1
            elif _BULLET.match(nxt) and not _BULLET.match(nxt).group(1) and len(line.strip()) <= 40 \
                    and not line.strip().endswith(("。", ".", "：", ":")) and lines[i + 1].strip():
                out.append(("h", 3, line.strip()))
                i += 1
            else:
                para = []
                while i < len(lines) and lines[i].strip() and not _HEADING.match(lines[i]) \
                        and not _BULLET.match(lines[i]):
                    para.append(lines[i].strip())
                    i += 1
                out.append(("p", para))
    return out


def _br(text):
    return "<br>".join(_inline(t) for t in text.split("\n"))


def notes_html(body, title=None, version=None, date=None, latest=False, footer=None):
    """HTML of one release like its GitHub page: a large title, the 最新
    badge / tag / date, then the notes (headings large, lists as lists)."""
    import html
    parts = []
    if title:
        parts.append('<h1 style="font-size:20px; margin-top:2px; margin-bottom:2px">%s</h1>' % html.escape(title))
        sub = []
        if latest:
            sub.append('<span style="%s">&nbsp;最新&nbsp;</span>' % BADGE)
        if version:
            sub.append("v%s" % html.escape(version))
        if date:
            sub.append("%s 公開" % html.escape(date))
        if sub:
            parts.append('<p style="color:%s; margin-top:0px">%s</p>' % (MUTED, "&nbsp;&nbsp;".join(sub)))
        parts.append("<hr>")
    for blk in _blocks(body, skip_title=bool(title)):
        if blk[0] == "h":
            size = {1: 18, 2: 16}.get(blk[1], 14)
            parts.append('<h%d style="font-size:%dpx; margin-top:14px; margin-bottom:4px">%s</h%d>'
                         % (min(blk[1] + 1, 6), size, _inline(blk[2]), min(blk[1] + 1, 6)))
            if blk[1] <= 2:
                parts.append("<hr>")
        elif blk[0] == "p":
            parts.append('<p style="margin-top:4px; margin-bottom:6px">%s</p>' % _br("\n".join(blk[1])))
        else:
            lis = []
            for text, kids in blk[1]:
                sub = "".join('<li style="margin-bottom:2px">%s</li>' % _br(k) for k in kids)
                lis.append('<li style="margin-bottom:4px">%s%s</li>' % (_br(text), "<ul>%s</ul>" % sub if sub else ""))
            parts.append('<ul style="margin-top:2px; margin-bottom:6px">%s</ul>' % "".join(lis))
    if footer:
        parts.append('<p style="color:%s; margin-top:16px">%s</p>'
                     % (MUTED, "<br>".join(html.escape(t) for t in footer.split("\n"))))
    return "\n".join(parts)


def notes_view():
    """The read-only view the notes are shown in (links open in the browser)."""
    from PySide6 import QtWidgets
    view = QtWidgets.QTextBrowser()
    view.setOpenExternalLinks(True)
    view.document().setDocumentMargin(10)
    return view


NOTES_FILE = "変更点.txt"           # in each release folder (make_release.py writes it from CHANGELOG.md)


def folder_notes(version):
    """The 変更点.txt of the release folder v<version>/ on GitHub ("" when none)."""
    try:
        return _get(RAW + urllib.parse.quote("v%s/%s" % (version, NOTES_FILE))).decode("utf-8").strip()
    except Exception:
        return ""


def local_notes(root):
    try:
        with open(os.path.join(root, NOTES_FILE), encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def versions_dir():
    import maya.cmds as cmds
    return os.path.join(cmds.internalVar(userAppDir=True), "simflow", "versions").replace("\\", "/")


def download(version, progress=None, dest=None):
    """Download the release folder v<version>/ from GitHub to
    <versions_dir>/v<version>/ and return that folder.  An existing complete
    download is reused.  ``progress(done, total)``."""
    dest = dest or versions_dir()
    target = os.path.join(dest, "v" + version).replace("\\", "/")
    if version_of(target) == version and os.path.isfile(os.path.join(target, "install_simflow.py")):
        return target
    tree = json.loads(_get(API + "/git/trees/%s?recursive=1" % GITHUB_BRANCH).decode("utf-8"))
    prefix = "v%s/" % version
    files = [t["path"] for t in tree.get("tree", []) if t.get("type") == "blob" and t["path"].startswith(prefix)]
    if not files:
        raise RuntimeError("GitHub に v%s がありません" % version)
    if tree.get("truncated"):
        raise RuntimeError("GitHub のファイルの一覧が大きすぎて、全部を取れませんでした")
    part = target + ".part"
    if os.path.isdir(part):
        shutil.rmtree(part)
    for i, path in enumerate(files):
        data = _get(RAW + urllib.parse.quote(path))
        out = os.path.join(part, path[len(prefix):])
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "wb") as f:
            f.write(data)
        if progress:
            progress(i + 1, len(files))
    if version_of(part) != version:
        shutil.rmtree(part, ignore_errors=True)
        raise RuntimeError("ダウンロードした v%s の中身が正しくありません（simflow/__init__.py のバージョンが %s）"
                           % (version, version_of(part)))
    if os.path.isdir(target):
        shutil.rmtree(target)
    os.rename(part, target)
    return target


# ---------------------------------------------------------------------------
# module file / shelf
# ---------------------------------------------------------------------------
def mod_path():
    import maya.cmds as cmds
    return os.path.join(cmds.internalVar(userAppDir=True), "modules", MOD_NAME).replace("\\", "/")


def installed_root():
    """Root written in an existing simflow.mod (None when not installed)."""
    path = mod_path()
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line.startswith("+"):
                parts = line.split(None, 3)
                return parts[3] if len(parts) > 3 else ""
    return ""


def _write_mod(root):
    path = mod_path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("+ %s %s %s\n" % (TOOL, version_of(root) or "0.0.0", root))
        f.write("PYTHONPATH+:=.\n")
    return path


def _shelf_top():
    import maya.mel as mel
    return mel.eval("$_sf_tmp = $gShelfTopLevel")


def _remove_buttons():
    import maya.cmds as cmds
    top = _shelf_top()
    removed = 0
    for shelf in cmds.tabLayout(top, query=True, childArray=True) or []:
        for b in cmds.shelfLayout(shelf, query=True, childArray=True) or []:
            if cmds.objectTypeUI(b) == "shelfButton" and cmds.shelfButton(b, query=True, docTag=True) == DOC_TAG:
                cmds.deleteUI(b)
                removed += 1
    return removed


def _menu_items(root):
    """Right-click items of the shelf button."""
    dev = globals().get("_dev_menu_items")
    return dev(root) if dev is not None and is_dev(root) else []




def _add_button(root):
    import maya.cmds as cmds
    top = _shelf_top()
    shelf = cmds.tabLayout(top, query=True, selectTab=True)
    cmds.setParent(top + "|" + shelf)
    items = _menu_items(root)
    kwargs = dict(label=TOOL, annotation="SIMFLOW（揺れもののシミュレーション）を開きます",
                  command=LAUNCH.format(root=root), sourceType="python", docTag=DOC_TAG)
    if items:
        kwargs.update(annotation=kwargs["annotation"] + "。右クリック：" + "・".join(t for t, _ in items),
                      menuItem=items, menuItemPython=list(range(len(items))))
    icon = root + "/simflow/icons/simflow.png"
    if os.path.isfile(icon):
        kwargs["image"] = icon
    else:
        kwargs.update(image="pythonFamily.png", imageOverlayLabel="SIM")
    button = cmds.shelfButton(**kwargs)
    cmds.saveAllShelves(top)
    return shelf, button


def _message(text):
    import maya.cmds as cmds
    print("[SIMFLOW] " + text.replace("\n", " "))
    try:
        cmds.inViewMessage(assistMessage=text.replace("\n", "<br>"), position="midCenter", fade=True,
                           fadeStayTime=4000)
    except RuntimeError:
        pass


def _close_panel():
    import maya.cmds as cmds
    ctrl = "SimflowMainWindowWorkspaceControl"
    if cmds.workspaceControl(ctrl, query=True, exists=True):
        cmds.workspaceControl(ctrl, edit=True, close=True)
        cmds.deleteUI(ctrl, control=True)


def _load(root):
    """Use the simflow under ``root`` in this Maya session: other SIMFLOW
    folders leave sys.path and the loaded modules are dropped."""
    norm = os.path.normcase(os.path.normpath(root))
    sys.path[:] = [p for p in sys.path if os.path.normcase(os.path.normpath(p or ".")) == norm
                   or not os.path.isfile(os.path.join(p or ".", "simflow", "__init__.py"))]
    if root not in sys.path:
        sys.path.insert(0, root)
    for k in [k for k in list(sys.modules) if k == "simflow" or k.startswith("simflow.")]:
        del sys.modules[k]
    import simflow
    return simflow


# ---------------------------------------------------------------------------
def install(root=HERE, launch=True):
    """Register ``root`` (a folder with simflow/), add the shelf button and
    (optionally) open SIMFLOW from it."""
    root = root.replace("\\", "/")
    if not version_of(root):
        raise RuntimeError("simflow フォルダが見つかりません: %s" % root)
    _close_panel()
    path = _write_mod(root)
    _remove_buttons()
    shelf, _button = _add_button(root)
    simflow = _load(root)
    _message("SIMFLOW v%s をインストールしました。\nシェルフ「%s」にボタンを追加しました。" % (version_of(root), shelf))
    print("[SIMFLOW] モジュールファイル: %s（%s）" % (path, root))
    if launch:
        simflow.show()
    return path


def uninstall():
    """Remove the module file and the shelf buttons (downloaded versions are kept)."""
    import maya.cmds as cmds
    path = mod_path()
    if os.path.isfile(path):
        os.remove(path)
    removed = _remove_buttons()
    cmds.saveAllShelves(_shelf_top())
    _close_panel()
    _message("SIMFLOW をアンインストールしました。\nシェルフのボタン %d 個と、モジュールファイルを削除しました。" % removed)
    return removed


# ---------------------------------------------------------------------------
# the dialog
# ---------------------------------------------------------------------------
def _main_window():
    from PySide6 import QtWidgets
    from shiboken6 import wrapInstance
    import maya.OpenMayaUI as omui
    return wrapInstance(int(omui.MQtUtil.mainWindow()), QtWidgets.QWidget)


def install_root(root, parent):
    """install(root); a failure is shown on ``parent``.  Returns root, or None."""
    from PySide6 import QtWidgets
    try:
        install(root)
    except Exception as exc:
        QtWidgets.QMessageBox.warning(parent, "SIMFLOW", "インストールできませんでした:\n%s" % exc)
        return None
    return root


def download_and_install(version, parent):
    """Download v<version> from GitHub (with the progress dialog) and install
    it; a failure is shown on ``parent``.  Returns the folder, or None."""
    from PySide6 import QtWidgets
    bar = QtWidgets.QProgressDialog("v%s をダウンロードしています..." % version, None, 0, 100, parent)
    bar.setWindowTitle("SIMFLOW")
    bar.setMinimumDuration(0)

    def progress(done, total):
        bar.setValue(int(100.0 * done / total))
        QtWidgets.QApplication.processEvents()
    try:
        try:
            root = download(version, progress)
        finally:
            bar.close()
    except Exception as exc:
        QtWidgets.QMessageBox.warning(parent, "SIMFLOW", "インストールできませんでした:\n%s" % exc)
        return None
    return install_root(root, parent)


def make_dialog(parent=None, remote=None, notes=None):
    """The 「SIMFLOW のインストール」 dialog.  ``remote`` / ``notes``: the
    GitHub versions / release notes (read from GitHub when None)."""
    from PySide6 import QtCore, QtWidgets

    dlg = QtWidgets.QDialog(parent or _main_window())
    dlg.setWindowTitle("SIMFLOW のインストール")
    dlg.resize(540, 640)
    lay = QtWidgets.QVBoxLayout(dlg)
    current = installed_root()
    cur_ver = version_of(current) if current else None
    if current:
        now = "インストール済み: v%s\n%s" % (cur_ver or "?", current)
    else:
        now = "まだインストールされていません。"
    lay.addWidget(QtWidgets.QLabel(now))
    lay.addWidget(QtWidgets.QLabel("入れるバージョンを選んでください。"))
    lst = QtWidgets.QListWidget()
    lay.addWidget(lst, 1)
    info = notes_view()
    lay.addWidget(info, 3)
    error = ""
    if remote is None:
        try:
            remote = remote_versions()
        except Exception as exc:
            remote, error = [], str(exc)
    if notes is None:
        notes = releases() if remote else {}
    # {version: text} (older callers) or {version: {"body", "date"}}
    rels = {v: (d if isinstance(d, dict) else {"body": d}) for v, d in notes.items()}

    def add(text, kind, value, data):
        it = QtWidgets.QListWidgetItem(text)
        it.setData(QtCore.Qt.UserRole, (kind, value, data))
        lst.addItem(it)
        return it

    def same(a, b):
        return a and b and os.path.normcase(os.path.normpath(a)) == os.path.normcase(os.path.normpath(b))

    for i, v in enumerate(remote):
        tags = (["最新"] if i == 0 else []) + (["インストール済み"] if v == cur_ver and current
                                               and not is_dev(current) else [])
        r = rels.get(v) or {}
        # the release page's text, else the folder's 変更点.txt (read when chosen: body None)
        add("v%s%s" % (v, ("（%s）" % "・".join(tags)) if tags else ""), "remote", v,
            {"body": r.get("body") or None, "date": r.get("date"), "latest": i == 0})
    local = version_of(HERE)
    if local:
        tags = ["このファイルのフォルダ"] + (["開発用"] if is_dev(HERE) else []) + (["インストール済み"] if same(current, HERE) else [])
        add("v%s（%s）" % (local, "・".join(tags)), "local", HERE,
            {"body": local_notes(HERE) or "（変更点の説明はありません）", "tags": "・".join(tags),
             "footer": "ダウンロードせずに、このフォルダをそのまま使います:\n%s" % HERE})
    if not remote:
        msg = "GitHub のバージョンの一覧を読めませんでした。" + ("\n" + error if error else "")
        it = add("（GitHub に接続できません）", "none", None, {"body": msg})
        it.setFlags(QtCore.Qt.NoItemFlags)

    def show_notes(it, _prev=None):
        if it is None:
            info.setHtml("")
            return
        kind, value, data = it.data(QtCore.Qt.UserRole)
        if kind == "remote":
            if data["body"] is None:
                data = dict(data, body=folder_notes(value) or "（変更点の説明はありません）")
                it.setData(QtCore.Qt.UserRole, (kind, value, data))
            info.setHtml(notes_html(data["body"], "SIMFLOW v%s" % value, value, data.get("date"), data.get("latest"),
                                    "GitHub の v%s/ をダウンロードしてインストールします。" % value))
        elif kind == "local":
            info.setHtml(notes_html(data["body"], "SIMFLOW v%s" % version_of(value), "%s（%s）"
                                    % (version_of(value), data["tags"]), footer=data["footer"]))
        else:
            info.setHtml(notes_html(data["body"]))
    lst.currentItemChanged.connect(show_notes)
    for i in range(lst.count()):
        if lst.item(i).flags() & QtCore.Qt.ItemIsEnabled:
            lst.setCurrentRow(i)
            break

    row = QtWidgets.QHBoxLayout()
    b_install = QtWidgets.QPushButton("インストール")
    b_uninstall = QtWidgets.QPushButton("アンインストール")
    b_uninstall.setEnabled(current is not None)
    b_close = QtWidgets.QPushButton("閉じる")
    row.addWidget(b_uninstall)
    row.addStretch(1)
    row.addWidget(b_install)
    row.addWidget(b_close)
    lay.addLayout(row)
    dlg.result_root = None

    def do_install():
        it = lst.currentItem()
        if it is None or not (it.flags() & QtCore.Qt.ItemIsEnabled):
            return
        kind, value, _note = it.data(QtCore.Qt.UserRole)
        root = download_and_install(value, dlg) if kind == "remote" else install_root(value, dlg)
        if root:
            dlg.result_root = root
            dlg.accept()

    def do_uninstall():
        if QtWidgets.QMessageBox.question(dlg, "SIMFLOW", "SIMFLOW をアンインストールしますか？\n"
                                          "（シェルフのボタンとモジュールファイルを削除します）") \
                != QtWidgets.QMessageBox.Yes:
            return
        uninstall()
        dlg.accept()

    b_install.clicked.connect(do_install)
    b_uninstall.clicked.connect(do_uninstall)
    b_close.clicked.connect(dlg.reject)
    lst.itemDoubleClicked.connect(lambda _it: do_install())
    dlg.list_widget, dlg.info, dlg.install_button = lst, info, b_install
    return dlg


def show_dialog(parent=None):
    return make_dialog(parent).exec()


# ---------------------------------------------------------------------------
# 「新しいバージョンがあります」: checked when the tool's panel opens
# ---------------------------------------------------------------------------
UPDATE_SKIP_VAR = "SIMFLOW_updateSkip"          # Maya optionVar: the version not to tell about
UPDATE_DATE_VAR = "SIMFLOW_updateCheckDate"     # Maya optionVar: the day GitHub was last read
UPDATE_MAX_NOTES = 5                            # versions whose notes the popup shows
_KEEP = []                                      # open popups / running checks (kept from the GC)


def newer_versions(current, remote):
    """The GitHub versions above ``current``, newest first."""
    if not current:
        return []
    return [v for v in remote if version_key(v) > version_key(current)]


def _option(name, value=None):
    import maya.cmds as cmds
    if value is not None:
        cmds.optionVar(stringValue=(name, value))
        return value
    return cmds.optionVar(query=name) if cmds.optionVar(exists=name) else ""


def update_html(current, newer, rels):
    """The popup's notes: every newer version like its release page, newest first."""
    parts = []
    for i, v in enumerate(newer[:UPDATE_MAX_NOTES]):
        r = rels.get(v) or {}
        parts.append(notes_html(r.get("body") or "（変更点の説明はありません）", "SIMFLOW v%s" % v, v,
                                r.get("date"), i == 0))
    if len(newer) > UPDATE_MAX_NOTES:
        parts.append('<p style="color:%s">ほかに %d 個の版があります（「バージョン...」で見られます）。</p>'
                     % (MUTED, len(newer) - UPDATE_MAX_NOTES))
    return '<br>'.join(parts)


def make_update_dialog(current, newer, rels, parent=None):
    """「SIMFLOW の新しいバージョン」: not modal (the work goes on)."""
    from PySide6 import QtCore, QtWidgets
    latest = newer[0]
    dlg = QtWidgets.QDialog(parent or _main_window())
    dlg.setWindowTitle("SIMFLOW の新しいバージョン")
    dlg.setAttribute(QtCore.Qt.WA_DeleteOnClose)
    dlg.resize(540, 600)
    lay = QtWidgets.QVBoxLayout(dlg)
    head = QtWidgets.QLabel("SIMFLOW の新しいバージョン <b>v%s</b> があります（いま使っているのは v%s）。"
                            % (latest, current))
    head.setWordWrap(True)
    lay.addWidget(head)
    view = notes_view()
    view.setHtml(update_html(current, newer, rels))
    lay.addWidget(view, 1)
    lay.addWidget(QtWidgets.QLabel("「v%s をインストール」で、ダウンロードしてすぐ切り替えます"
                                   "（ほかの版は「バージョン...」から）。" % latest))
    row = QtWidgets.QHBoxLayout()
    b_skip = QtWidgets.QPushButton("この版は知らせない")
    b_later = QtWidgets.QPushButton("あとで")
    b_open = QtWidgets.QPushButton("バージョン...")
    b_install = QtWidgets.QPushButton("v%s をインストール" % latest)
    b_install.setDefault(True)
    row.addWidget(b_skip)
    row.addStretch(1)
    row.addWidget(b_later)
    row.addWidget(b_open)
    row.addWidget(b_install)
    lay.addLayout(row)

    def skip():
        _option(UPDATE_SKIP_VAR, latest)
        dlg.reject()

    def open_versions():
        import maya.utils
        dlg.accept()
        maya.utils.executeDeferred(show_dialog)
    def install_latest():
        # installing closes the tool's panel and opens it again with the new version
        for b in (b_skip, b_later, b_open, b_install):
            b.setEnabled(False)
        root = download_and_install(latest, dlg)
        if root:
            dlg.accept()
        else:                                  # failed (shown): the popup stays
            for b in (b_skip, b_later, b_open, b_install):
                b.setEnabled(True)
    b_skip.clicked.connect(skip)
    b_later.clicked.connect(dlg.reject)
    b_open.clicked.connect(open_versions)
    b_install.clicked.connect(install_latest)
    dlg.view, dlg.skip_button, dlg.later_button, dlg.open_button = view, b_skip, b_later, b_open
    dlg.install_button = b_install
    return dlg


def _fetch_update():
    """(GitHub versions, release data) with the notes of the newer versions
    that have no release page (read here: on the thread)."""
    remote = remote_versions()
    rels = releases()
    for v in newer_versions(version_of(HERE), remote)[:UPDATE_MAX_NOTES]:
        if not (rels.get(v) or {}).get("body"):
            rels[v] = dict(rels.get(v) or {}, body=folder_notes(v))
    return remote, rels


def check_for_update(force=False, fetch=None, on_done=None, parent=None):
    """When the tool opens: if GitHub has a version newer than this one, show
    「SIMFLOW の新しいバージョン」.  Nothing for the development version, at
    most once a day, nothing for a version chosen 「この版は知らせない」
    (``force``: always).  GitHub is read on a thread, so Maya never waits;
    offline / slow: nothing is shown.  ``on_done(dialog or None)`` is called
    at the end (for checks).  Returns False when it did not look."""
    import datetime
    import threading
    from PySide6 import QtCore
    current = version_of(HERE)
    today = datetime.date.today().isoformat()
    if not force and (is_dev(HERE) or not current or _option(UPDATE_DATE_VAR) == today):
        return False
    box = {}

    def work():
        try:
            box["data"] = (fetch or _fetch_update)()
        except Exception as exc:
            box["error"] = exc
    th = threading.Thread(target=work, name="SIMFLOW-update-check", daemon=True)
    timer = QtCore.QTimer(parent or _main_window())
    started = datetime.datetime.now()
    _KEEP.append(timer)

    def poll():
        late = (datetime.datetime.now() - started).total_seconds() > 3 * TIMEOUT
        if th.is_alive() and not late:
            return
        timer.stop()
        _KEEP.remove(timer)
        timer.deleteLater()
        dlg = None
        if "data" in box:
            _option(UPDATE_DATE_VAR, today)
            remote, rels = box["data"]
            newer = newer_versions(current, remote)
            if newer and (force or _option(UPDATE_SKIP_VAR) != newer[0]):
                dlg = make_update_dialog(current, newer, rels, parent)
                dlg.finished.connect(lambda *_: dlg in _KEEP and _KEEP.remove(dlg))
                _KEEP.append(dlg)
                dlg.show()
        else:
            print("[SIMFLOW] 新しいバージョンを確かめられませんでした: %s" % box.get("error", "時間切れ"))
        if on_done:
            on_done(dlg)
    timer.timeout.connect(poll)
    th.start()
    timer.start(250)
    return True


def onMayaDroppedPythonFile(obj):
    """Called by Maya when this file is dropped onto the viewport."""
    show_dialog()
    return True
