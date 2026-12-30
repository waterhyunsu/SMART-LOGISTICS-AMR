"""Single-use destination selection over the robot's local Unix socket.

The PC calls the client via SSH. No TCP listener, command queue, coordinates
or motor authorization. A successful send only means the request was written.
"""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import socket
import time


def _path(directory):
    path = Path(directory).resolve(strict=True)
    st = path.stat()
    if not path.is_dir() or st.st_uid != os.geteuid() or st.st_mode & 0o077:
        raise ValueError('기체 계정 전용 폴더가 필요합니다.')
    return str(path / 'target.sock')


def send(directory, target):
    if target not in ('F75', 'HOME'):
        raise ValueError('F75 또는 HOME만 지정하세요.')
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
        client.settimeout(2)
        client.connect(_path(directory))
        client.sendall(target.encode('ascii'))


@contextmanager
def inbox(directory):
    """Only while parked, before opening motor I/O. No stale file takeover."""
    path = _path(directory)
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
        server.bind(path)
        try:
            server.listen(1)
            expires = time.monotonic() + 30.

            def take():
                left = expires - time.monotonic()
                if left <= 0:
                    raise TimeoutError('목적지 대기 시간 만료')
                server.settimeout(left)
                with server.accept()[0] as client:
                    server.close()
                    client.settimeout(2.)
                    payload = client.recv(5)
                    if time.monotonic() >= expires or payload not in (b'F75', b'HOME'):
                        raise ValueError('유효하지 않은 목적지 요청')
                    return payload.decode('ascii')

            yield take
        finally:
            os.unlink(path)


def main():
    parser = argparse.ArgumentParser(description='현재 대기 중인 기체에 목적지 이름만 전달합니다.')
    parser.add_argument('directory', type=Path)
    parser.add_argument('target', choices=('F75', 'HOME'))
    args = parser.parse_args()
    send(args.directory, args.target)
    print('목적지 요청 전송 완료. 실행과 도착은 기체에서 확인하세요.')


if __name__ == '__main__':
    main()
