#!/usr/bin/env python3
"""Prepare local HTTPS files and phone pairing instructions. No system CA edits."""
import datetime
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import secrets
import subprocess

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.hazmat.backends import default_backend
from cryptography.x509.oid import NameOID, ExtendedKeyUsageOID

ROOT = Path(__file__).resolve().parents[1]
STATE = ROOT/'runtime/mobile_voice'


def private_write(path, data):
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(data)


def prepare(export_desktop=True):
    STATE.mkdir(parents=True, exist_ok=True)
    config = json.loads((ROOT/'config/mobile_voice.json').read_text())
    addresses = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr'], text=True))
    ips = ['127.0.0.1']
    for row in sorted(addresses, key=lambda r: 0 if r['ifname'].startswith('wl') else 1):
        if row['ifname'].startswith(('wl', 'eth', 'en')) and row.get('operstate') == 'UP':
            ips.extend(a['local'] for a in row.get('addr_info', []) if a.get('scope') == 'global')
    ips = list(dict.fromkeys(ips))
    now = datetime.datetime.utcnow()
    if not (STATE/'ca.key').exists():
        key = rsa.generate_private_key(public_exponent=65537, key_size=2048, backend=default_backend())
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, 'Autolabor Phone Local CA')])
        ca = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
              .serial_number(x509.random_serial_number()).not_valid_before(now-datetime.timedelta(days=1))
              .not_valid_after(now+datetime.timedelta(days=1825))
              .add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True)
              .add_extension(x509.KeyUsage(False, False, False, False, False, True, True, False, False), critical=True)
              .sign(key, hashes.SHA256(), default_backend()))
        private_write(STATE/'ca.key', key.private_bytes(serialization.Encoding.PEM,
                      serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        (STATE/'phone-ca.crt').write_bytes(ca.public_bytes(serialization.Encoding.PEM))
    key = serialization.load_pem_private_key((STATE/'ca.key').read_bytes(), password=None, backend=default_backend())
    ca = x509.load_pem_x509_certificate((STATE/'phone-ca.crt').read_bytes(), default_backend())
    regenerate = not (STATE/'server.crt').exists()
    if not regenerate:
        cert = x509.load_pem_x509_certificate((STATE/'server.crt').read_bytes(), default_backend())
        names = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
        regenerate = (set(ips) != set(str(v) for v in names.get_values_for_type(x509.IPAddress)) or
                      cert.not_valid_after < now+datetime.timedelta(days=7))
    if regenerate:
        server_key = rsa.generate_private_key(public_exponent=65537, key_size=2048, backend=default_backend())
        cert = (x509.CertificateBuilder().subject_name(x509.Name([
            x509.NameAttribute(NameOID.COMMON_NAME, 'Autolabor Voice Navigation')]))
            .issuer_name(ca.subject).public_key(server_key.public_key()).serial_number(x509.random_serial_number())
            .not_valid_before(now-datetime.timedelta(days=1)).not_valid_after(now+datetime.timedelta(days=365))
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address(a)) for a in ips]+
                                                      [x509.DNSName('localhost')]), critical=False)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .sign(key, hashes.SHA256(), default_backend()))
        private_write(STATE/'server.key', server_key.private_bytes(serialization.Encoding.PEM,
                      serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        (STATE/'server.crt').write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    if not (STATE/'access.key').exists():
        private_write(STATE/'access.key', secrets.token_urlsafe(32).encode())
    host = next((a for a in ips if a != '127.0.0.1'), '127.0.0.1')
    setup_url = 'http://%s:%s' % (host, config['setup_port'])
    app_url = 'https://%s:%s/' % (host, config['https_port'])
    pair_url = app_url+'#key='+(STATE/'access.key').read_text().strip()
    fingerprint = ca.fingerprint(hashes.SHA256()).hex()
    public = {'setup_url': setup_url, 'app_url': app_url, 'ips': ips, 'ca_sha256': fingerprint}
    (STATE/'connection.json').write_text(json.dumps(public, ensure_ascii=False, indent=2)+'\n')
    desktop = Path.home()/'Desktop/手机语音导航'
    if export_desktop and desktop.parent.exists():
        desktop.mkdir(exist_ok=True)
        (desktop/'phone-ca.crt').write_bytes((STATE/'phone-ca.crt').read_bytes())
        private_write(desktop/'连接说明.txt', (
            '手机与机器人连接同一个局域网。\n\n1. 用手机Chrome打开 '+setup_url+
            '，下载 phone-ca.crt。\n2. 在安卓设置搜索“安装证书”，选择“CA证书”，安装刚下载的文件。'+
            '\n   名称：Autolabor Phone Local CA\n   SHA256：'+fingerprint+
            '\n3. 扫描本文件夹中的“连接二维码.png”，或在Chrome打开下面的专用链接。'+
            '\n4. 浏览器菜单选择“添加到主屏幕”或“安装应用”。\n5. 点击录音，结束并发送，等待识别和指令结果。'+
            '\n\n专用连接链接（不要公开分享）：\n'+pair_url+
            '\n\n录音最长30秒。导航执行权限沿用Qt；当前底盘关闭时仅作解析预览。'+
            '\n换Wi-Fi后执行 python3 scripts/mobile_voice_setup.py 更新IP及二维码。\n').encode())
        try:
            import sys
            sys.path.insert(0, str(STATE/'python'))
            import qrcode
            qrcode.make(pair_url).save(str(desktop/'连接二维码.png'))
        except ImportError:
            pass
    return public


if __name__ == '__main__':
    print(json.dumps(prepare(), ensure_ascii=False, indent=2))
