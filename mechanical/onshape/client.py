"""Minimal Onshape REST client. Keys come from ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY (never stored)."""
import json, os, time
import requests

BASE = "https://cad.onshape.com/api/v10"


class Onshape:
    def __init__(self):
        self.s = requests.Session()
        self.s.auth = (os.environ["ONSHAPE_ACCESS_KEY"], os.environ["ONSHAPE_SECRET_KEY"])
        self.s.headers.update({"Accept": "application/json;charset=UTF-8; qs=0.09"})

    def req(self, method, path, body=None, params=None, files=None, data=None, raw=False):
        for attempt in range(6):
            r = self.s.request(method, BASE + path, json=body, params=params, files=files, data=data, timeout=300)
            if r.status_code == 429:  # rate limited: back off
                time.sleep(int(r.headers.get("Retry-After", 2 ** attempt)))
                continue
            break
        if r.status_code >= 400:
            raise RuntimeError(f"{method} {path} -> {r.status_code}: {r.text[:2000]}")
        if raw:
            return r
        return r.json() if r.text else None

    get = lambda self, p, **k: self.req("GET", p, **k)
    post = lambda self, p, b=None, **k: self.req("POST", p, b, **k)
    delete = lambda self, p, **k: self.req("DELETE", p, **k)
