# -*- coding: utf-8 -*-
"""mav ftp."""

import pathlib

import pytest
from mavros_msgs.msg import FileEntry

import mavros.cmd.ftp as ftp_module
from mavros.nuttx_crc32 import nuttx_crc32

# more than one page, and the last one is not full
CONTENT = bytes(range(256)) * 40 + b"tail"


class RemoteFile:
    """What FTPPlugin.open() gives: FTPFile without the services behind it."""

    def __init__(self, data: bytes = b""):
        self.data = bytearray(data)
        self.size = len(data)
        self.offset = 0
        self.reads = []
        self.closed = False

    def read(self, size):
        self.reads.append(size)
        end = self.offset + size
        buf = self.data[self.offset:end]
        self.offset += len(buf)
        return buf

    def write(self, buf):
        del self.data[self.offset:]
        self.data += buf
        self.offset += len(buf)
        self.size = max(self.size, self.offset)

    def tell(self):
        return self.offset

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True


@pytest.fixture(autouse=True)
def pwd_file(monkeypatch, tmp_path):
    """Keep the tests away from the real pwd file and from the user's home."""
    pwd = tmp_path / "mavftp_pwd"
    monkeypatch.setattr(ftp_module, "FTP_PWD_FILE", pwd)
    monkeypatch.delenv("MAVFTP_HOME", raising=False)
    return pwd


@pytest.fixture
def local(monkeypatch, tmp_path):
    """Work in an empty local directory."""
    d = tmp_path / "local"
    d.mkdir()
    monkeypatch.chdir(d)
    return d


def test_resolve_path_default_is_root():
    assert ftp_module.resolve_path() == pathlib.Path("/")
    assert ftp_module.resolve_path("log") == pathlib.Path("/log")
    assert ftp_module.resolve_path("/fs/microsd") == pathlib.Path("/fs/microsd")


def test_resolve_path_home_from_environment(monkeypatch):
    monkeypatch.setenv("MAVFTP_HOME", "/fs/microsd")

    assert ftp_module.resolve_path() == pathlib.Path("/fs/microsd")
    assert ftp_module.resolve_path("log") == pathlib.Path("/fs/microsd/log")


def test_resolve_path_pwd_file(pwd_file, monkeypatch):
    monkeypatch.setenv("MAVFTP_HOME", "/ignored")
    pwd_file.write_text("/fs/microsd/log")

    assert ftp_module.resolve_path() == pathlib.Path("/fs/microsd/log")
    assert ftp_module.resolve_path("a.ulg") == pathlib.Path("/fs/microsd/log/a.ulg")
    assert ftp_module.resolve_path("../etc") == pathlib.Path("/fs/microsd/etc")
    assert ftp_module.resolve_path("/etc") == pathlib.Path("/etc")


def test_cd(mav, pwd_file):
    assert mav("ftp", "cd", "/fs/microsd").exit_code == 0
    assert pwd_file.read_text() == "/fs/microsd"

    assert mav("ftp", "cd", "log").exit_code == 0
    assert pwd_file.read_text() == "/fs/microsd/log"

    assert mav("ftp", "cd", "..").exit_code == 0
    assert pwd_file.read_text() == "/fs/microsd"

    # no path: back to home
    assert mav("ftp", "cd").exit_code == 0
    assert not pwd_file.exists()
    assert mav("ftp", "cd").exit_code == 0


def test_ls(mav, pwd_file):
    pwd_file.write_text("/fs")
    mav.client.ftp.listdir.return_value = [
        FileEntry(name="log", type=FileEntry.TYPE_DIRECTORY, size=0),
        FileEntry(name="params", type=FileEntry.TYPE_FILE, size=1234),
    ]

    ret = mav("ftp", "ls")

    assert ret.exit_code == 0
    assert ret.output == "log/\t0\nparams\t1234\n"
    mav.client.ftp.listdir.assert_called_once_with("/fs")

    mav("ftp", "ls", "microsd")
    mav.client.ftp.listdir.assert_called_with("/fs/microsd")


@pytest.mark.parametrize(
    "command, method",
    [("rm", "unlink"), ("mkdir", "mkdir"), ("rmdir", "rmdir")],
)
def test_path_commands(mav, pwd_file, command, method):
    pwd_file.write_text("/fs")

    assert mav("ftp", command, "a").exit_code == 0
    getattr(mav.client.ftp, method).assert_called_once_with("/fs/a")

    assert mav("ftp", command, "/b/c").exit_code == 0
    getattr(mav.client.ftp, method).assert_called_with("/b/c")

    # path is required
    assert mav("ftp", command).exit_code == 2


def test_mv(mav, pwd_file):
    pwd_file.write_text("/fs")

    ret = mav("ftp", "mv", "a", "b")

    assert ret.exit_code == 0, ret.output
    mav.client.ftp.rename.assert_called_once_with("/fs/a", "/fs/b")

    ret = mav("ftp", "rename", "/etc/a", "b")

    assert ret.exit_code == 0, ret.output
    mav.client.ftp.rename.assert_called_with("/etc/a", "/fs/b")

    assert mav("ftp", "mv").exit_code == 2
    assert mav("ftp", "mv", "a").exit_code == 2


def test_help_lists_mv_alias(mav):
    ret = mav("ftp", "--help")

    assert ret.exit_code == 0, ret.output
    assert "mv (rename)" in ret.output


def test_reset(mav):
    assert mav("ftp", "reset").exit_code == 0
    mav.client.ftp.reset_server.assert_called_once_with()


def test_download(mav, local):
    remote = RemoteFile(CONTENT)
    mav.client.ftp.open.return_value = remote
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT)

    ret = mav("ftp", "download", "/fs/microsd/log/a.ulg")

    assert ret.exit_code == 0, ret.output
    assert (local / "a.ulg").read_bytes() == CONTENT
    mav.client.ftp.open.assert_called_once_with("/fs/microsd/log/a.ulg", "r")
    mav.client.ftp.checksum.assert_called_once_with("/fs/microsd/log/a.ulg")
    assert remote.closed
    assert set(remote.reads) == {ftp_module.FTP_PAGE_SIZE}


def test_download_to_a_named_file(mav, local, pwd_file):
    pwd_file.write_text("/fs")
    mav.client.ftp.open.return_value = RemoteFile(CONTENT)

    ret = mav("ftp", "download", "--no-verify", "-q", "a.bin", "b.bin")

    assert ret.exit_code == 0, ret.output
    assert ret.output == ""
    assert (local / "b.bin").read_bytes() == CONTENT
    mav.client.ftp.open.assert_called_once_with("/fs/a.bin", "r")
    mav.client.ftp.checksum.assert_not_called()


def test_download_verification_fails(mav, local):
    mav.client.ftp.open.return_value = RemoteFile(CONTENT)
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT) ^ 1

    ret = mav("ftp", "download", "/a.bin")

    assert ret.exit_code == 1
    assert "Verification failed" in ret.output


def test_cat(mav):
    mav.client.ftp.open.return_value = RemoteFile(b"hello\nworld\n")

    ret = mav("ftp", "cat", "/etc/rc.txt")

    assert ret.exit_code == 0, ret.output
    assert ret.stdout_bytes == b"hello\nworld\n"
    mav.client.ftp.open.assert_called_once_with("/etc/rc.txt", "r")
    mav.client.ftp.checksum.assert_not_called()


def test_upload(mav, local, pwd_file):
    pwd_file.write_text("/fs")
    (local / "a.bin").write_bytes(CONTENT)
    remote = RemoteFile()
    mav.client.ftp.open.return_value = remote
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT)

    ret = mav("ftp", "upload", "a.bin")

    assert ret.exit_code == 0, ret.output
    assert bytes(remote.data) == CONTENT
    assert remote.closed
    mav.client.ftp.open.assert_called_once_with("/fs/a.bin", "w")
    mav.client.ftp.checksum.assert_called_once_with("/fs/a.bin")


def test_upload_to_a_named_file_without_overwrite(mav, local):
    (local / "a.bin").write_bytes(CONTENT)
    remote = RemoteFile()
    mav.client.ftp.open.return_value = remote

    ret = mav("ftp", "upload", "-W", "-v", "-q", "a.bin", "/etc/b.bin")

    assert ret.exit_code == 0, ret.output
    assert ret.output == ""
    assert bytes(remote.data) == CONTENT
    mav.client.ftp.open.assert_called_once_with("/etc/b.bin", "cw")
    mav.client.ftp.checksum.assert_not_called()


def test_upload_verification_fails(mav, local):
    (local / "a.bin").write_bytes(CONTENT)
    mav.client.ftp.open.return_value = RemoteFile()
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT) ^ 1

    ret = mav("ftp", "upload", "-q", "a.bin")

    assert ret.exit_code == 1
    assert "Verification failed" in ret.output


def test_upload_needs_a_local_file(mav, local):
    ret = mav("ftp", "upload", "missing.bin")

    assert ret.exit_code == 2
    mav.client.ftp.open.assert_not_called()


def test_verify(mav, local, pwd_file):
    pwd_file.write_text("/fs")
    (local / "a.bin").write_bytes(CONTENT)
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT)

    ret = mav("ftp", "verify", "a.bin")

    assert ret.exit_code == 0, ret.output
    assert ret.output == "a.bin: OK\n"
    mav.client.ftp.checksum.assert_called_once_with("/fs/a.bin")

    ret = mav("ftp", "verify", "a.bin", "/etc/b.bin")
    assert ret.exit_code == 0, ret.output
    mav.client.ftp.checksum.assert_called_with("/etc/b.bin")


def test_verify_verbose_shows_both_checksums(mav, local):
    (local / "a.bin").write_bytes(CONTENT)
    crc = nuttx_crc32(CONTENT)
    mav.client.ftp.checksum.return_value = crc

    ret = mav("--verbose", "ftp", "verify", "a.bin", "/etc/b.bin")

    assert ret.exit_code == 0, ret.output
    assert f"0x{crc:08x}  a.bin" in ret.output
    assert f"0x{crc:08x}  b.bin" in ret.output


def test_verify_fault(mav, local):
    (local / "a.bin").write_bytes(CONTENT)
    mav.client.ftp.checksum.return_value = nuttx_crc32(CONTENT) ^ 1

    ret = mav("ftp", "verify", "a.bin")

    assert ret.exit_code == 1
    assert ret.output == "a.bin: FAULT\n"
