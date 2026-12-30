"""Serve our first paint from the same loopback port as Viser."""

from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

BOOT = """
<style>
html,body { margin:0; background:#13181e }
html:not(.tron-ready) body > :not(#tron-boot) { visibility:hidden!important }
#tron-boot { position:fixed;inset:0;z-index:2147483647;display:grid;place-content:center;
  text-align:center;background:radial-gradient(ellipse at center,#223240,#13181e 74%);
  color:#ecf3fa;font:14px/1.6 system-ui,sans-serif }
#tron-boot b { font-size:29px;letter-spacing:-1px }
#tron-boot span {color:#55dfc2}
#tron-boot p {margin:12px 0;color:#c6d2dd}
#tron-boot small {display:block;color:#97aebe}
#tron-boot i {margin:8px auto;width:190px;height:3px;border-radius:6px;background:#344450;overflow:hidden}
#tron-boot i:before {content:"";display:block;width:42%;height:100%;background:#55dfc2;
 animation:tron-progress 1.4s ease-in-out infinite alternate}
#tron-boot a {color:#55dfc2}
@keyframes tron-progress {to{transform:translateX(140%)}}
@media(prefers-reduced-motion:reduce){#tron-boot i:before{animation:none;width:100%}}
</style>
<div id="tron-boot" role="status"><b>Tron2 <span>GUI</span></b><i></i>
<p>正在加载工作空间<small>Loading workspace</small></p>
<a href="" hidden>重新加载 / Reload</a></div>
<script>setTimeout(()=>{const a=document.querySelector('#tron-boot a');if(a)a.hidden=false},12000)</script>
"""


def first_paint(html):
    if "<body>" not in html or 'id="root"' not in html:
        raise RuntimeError("Unexpected Viser client. Install the locked dependencies.")
    return html.replace("<body>", "<body>" + BOOT, 1)


@contextmanager
def workspace_server(port):
    import viser

    # Viser 1.1 ships a single-file web app. Its high-level constructor does
    # not expose http_server_root. Scope the override to CLI construction only.
    with TemporaryDirectory(prefix="tron2-gui-") as folder:
        root = Path(folder)
        index = Path(viser.__file__).parent / "client/build/index.html"
        (root / "index.html").write_text(first_paint(index.read_text("utf-8")), encoding="utf-8")
        transport = viser.infra.WebsockServer

        def local_transport(*args, **kwargs):
            kwargs["http_server_root"] = root
            return transport(*args, **kwargs)

        with patch.object(viser.infra, "WebsockServer", local_transport):
            server = viser.ViserServer(host="127.0.0.1", port=port, label="Tron2 GUI")
        try:
            yield server
        finally:
            server.stop()
