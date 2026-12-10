"""One server-side browser session, retained until logout or a page-close signal."""
from collections import OrderedDict
from dataclasses import dataclass
from hmac import compare_digest
from secrets import token_urlsafe
from threading import Lock
from time import monotonic

COOKIE = "jetson_demo"


@dataclass(slots=True)
class Session:
    token: str
    owner: str | None = None
    attached: bool = False


class Sessions:
    def __init__(self, password: str):
        self._password = password.encode()
        self._session: Session | None = None
        self._lock = Lock()
        self._attempts: OrderedDict[str, tuple[float, int]] = OrderedDict()

    def login(self, password: str, client: str) -> tuple[str, str | None]:
        now = monotonic()
        with self._lock:
            if self._session is not None:
                return "occupied", None
            first, attempts = self._attempts.get(client, (now, 0))
            if now - first >= 30:
                first, attempts = now, 0
            if attempts >= 6:
                return "limited", None
            if not compare_digest(password.encode(), self._password):
                self._attempts[client] = (first, attempts + 1)
                self._attempts.move_to_end(client)
                if len(self._attempts) > 256:
                    self._attempts.popitem(last=False)
                return "denied", None
            self._attempts.pop(client, None)
            token = token_urlsafe(32)
            self._session = Session(token)
            return "ok", token

    def _matches(self, token: str | None) -> bool:
        return (self._session is not None and token is not None and token.isascii()
                and compare_digest(self._session.token, token))

    def owns(self, token: str | None, owner: str | None = None) -> bool:
        with self._lock:
            return (self._matches(token)
                    and (owner is None or self._session.attached and owner == self._session.owner))

    def attach(self, token: str | None, owner: str) -> bool:
        with self._lock:
            if not self._matches(token) or self._session.attached:
                return False
            self._session.owner = owner
            self._session.attached = True
            return True

    def detach(self, token: str | None, owner: str) -> bool:
        with self._lock:
            if not self._matches(token) or self._session.owner != owner or not self._session.attached:
                return False
            self._session.attached = False
            return True

    def begin_page_close(self, token: str | None, owner: str) -> bool:
        with self._lock:
            if not self._matches(token) or self._session.owner != owner:
                return False
            self._session.attached = False
            return True

    def finish_page_close(self, token: str | None, owner: str) -> bool:
        with self._lock:
            if not self._matches(token) or self._session.owner != owner or self._session.attached:
                return False
            self._session = None
            return True

    def release(self, token: str | None) -> bool:
        with self._lock:
            if not self._matches(token):
                return False
            self._session = None
            return True
