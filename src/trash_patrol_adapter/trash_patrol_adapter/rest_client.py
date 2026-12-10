"""平台 REST 客户端。

使用标准库 urllib，不引入第三方依赖。
平台返回结构：{"request_id":..., "success": bool, "error_code": int, ...}
success=false 或网络异常统一返回 None，由调用方保持上一次缓存，避免抖动。

实测结论（2026-12-08，XC-MIN-V1 / 10.42.0.142）：
- 写动作 moveto 使用 PUT，扁平体 {x,y,z,yaw,flags}；POST 返回 404。
- cancel_action 使用 PUT，空体 {} 取消全部。
"""
import json
import urllib.error
import urllib.parse
import urllib.request


class RestClient:
    def __init__(self, base_url, timeout_sec=1.0, logger=None):
        self._base = base_url.rstrip('/')
        self._timeout = float(timeout_sec)
        self._log = logger

    def _url(self, path, query=None):
        url = self._base + path
        if query:
            url += '?' + urllib.parse.urlencode(query)
        return url

    def get(self, path, query=None):
        req = urllib.request.Request(self._url(path, query), method='GET')
        return self._send(req, path)

    def put(self, path, body=None):
        return self._send(self._json_request('PUT', path, body), path)

    def post(self, path, body=None):
        return self._send(self._json_request('POST', path, body), path)

    def _json_request(self, method, path, body):
        data = json.dumps(body if body is not None else {}).encode('utf-8')
        return urllib.request.Request(
            self._url(path), data=data, method=method,
            headers={'Content-Type': 'application/json'})

    def _send(self, req, path):
        try:
            with urllib.request.urlopen(req, timeout=self._timeout) as resp:
                data = json.loads(resp.read().decode('utf-8'))
        except (urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            if self._log:
                self._log.warning(f'REST {req.get_method()} {path} 失败: {exc}')
            return None
        if isinstance(data, dict) and data.get('success') is False:
            if self._log:
                self._log.warning(
                    f'REST {req.get_method()} {path} 返回失败: '
                    f'{data.get("error_message")}')
            return None
        return data
