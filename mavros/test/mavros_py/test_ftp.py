# -*- coding: utf-8 -*-

import errno
import os
from unittest.mock import MagicMock

import pytest
from mavros_msgs.msg import FileEntry
from mavros_msgs.srv import (
    FileChecksum,
    FileClose,
    FileList,
    FileMakeDir,
    FileOpen,
    FileRead,
    FileRemove,
    FileRemoveDir,
    FileRename,
    FileTruncate,
    FileWrite,
)
from std_srvs.srv import Empty

from mavros.ftp import FTPPlugin

CLIENTS = {
    "cli_open": FileOpen,
    "cli_close": FileClose,
    "cli_read": FileRead,
    "cli_write": FileWrite,
    "cli_truncate": FileTruncate,
    "cli_listdir": FileList,
    "cli_unlink": FileRemove,
    "cli_mkdir": FileMakeDir,
    "cli_rmdir": FileRemoveDir,
    "cli_rename": FileRename,
    "cli_checksum": FileChecksum,
    "cli_reset": Empty,
}


@pytest.fixture
def ftp(fake_node):
    """FTPPlugin, every service answers with success until told otherwise."""
    plugin = FTPPlugin(fake_node)
    for name, srv_type in CLIENTS.items():
        cli = MagicMock(name=name)
        cli.call.return_value = srv_type.Response()
        if hasattr(cli.call.return_value, "success"):
            cli.call.return_value.success = True
        # cached_property keeps its value in the instance
        plugin.__dict__[name] = cli
    return plugin


def fail(cli, code):
    cli.call.return_value.success = False
    cli.call.return_value.r_errno = code


@pytest.mark.parametrize(
    "mode, request_mode",
    [
        ("r", FileOpen.Request.MODE_READ),
        ("rb", FileOpen.Request.MODE_READ),
        ("w", FileOpen.Request.MODE_WRITE),
        ("wb", FileOpen.Request.MODE_WRITE),
        ("cw", FileOpen.Request.MODE_CREATE),
    ],
)
def test_open(ftp, mode, request_mode):
    ftp.cli_open.call.return_value.size = 1234

    f = ftp.open("/fs/a.bin", mode)

    ftp.cli_open.call.assert_called_once_with(
        FileOpen.Request(file_path="/fs/a.bin", mode=request_mode)
    )
    assert (f.name, f.mode, f.size, f.tell()) == ("/fs/a.bin", mode, 1234, 0)
    assert not f.closed


def test_open_default_mode_is_read(ftp):
    ftp.open("/fs/a.bin")

    assert ftp.cli_open.call.call_args.args[0].mode == FileOpen.Request.MODE_READ


def test_open_unknown_mode(ftp):
    with pytest.raises(ValueError, match="Unknown open mode: a"):
        ftp.open("/fs/a.bin", "a")

    ftp.cli_open.call.assert_not_called()
    ftp.cli_close.call.assert_not_called()


def test_open_fails(ftp):
    fail(ftp.cli_open, errno.ENOENT)

    with pytest.raises(IOError) as ex:
        ftp.open("/fs/missing")

    assert ex.value.errno == errno.ENOENT
    assert ex.value.strerror == os.strerror(errno.ENOENT)
    # nothing was opened: nothing to close
    ftp.cli_close.call.assert_not_called()


def test_close(ftp):
    f = ftp.open("/fs/a.bin")

    f.close()

    assert f.closed
    ftp.cli_close.call.assert_called_once_with(FileClose.Request(file_path="/fs/a.bin"))

    # the second close does nothing
    f.close()
    del f
    ftp.cli_close.call.assert_called_once()


def test_close_fails(ftp):
    f = ftp.open("/fs/a.bin")
    fail(ftp.cli_close, errno.EBADF)

    with pytest.raises(IOError):
        f.close()

    # not to be closed again
    assert f.closed


def test_context_manager_closes(ftp):
    with ftp.open("/fs/a.bin") as f:
        assert not f.closed

    assert f.closed
    ftp.cli_close.call.assert_called_once()


def test_file_is_closed_when_dropped(ftp):
    ftp.open("/fs/a.bin")

    ftp.cli_close.call.assert_called_once()


def test_read(ftp):
    ftp.cli_open.call.return_value.size = 6
    f = ftp.open("/fs/a.bin")

    ftp.cli_read.call.return_value.data = b"abcd"
    assert f.read(4) == bytearray(b"abcd")
    ftp.cli_read.call.assert_called_with(
        FileRead.Request(file_path="/fs/a.bin", offset=0, size=4)
    )
    assert f.tell() == 4

    # the server gives what is left
    ftp.cli_read.call.return_value.data = b"ef"
    assert f.read(4) == bytearray(b"ef")
    ftp.cli_read.call.assert_called_with(
        FileRead.Request(file_path="/fs/a.bin", offset=4, size=4)
    )
    assert f.tell() == 6

    ftp.cli_read.call.return_value.data = b""
    assert f.read() == bytearray()
    assert ftp.cli_read.call.call_args.args[0].size == 1
    assert f.tell() == 6


def test_read_fails(ftp):
    f = ftp.open("/fs/a.bin")
    fail(ftp.cli_read, errno.EIO)

    with pytest.raises(IOError) as ex:
        f.read(4)

    assert ex.value.errno == errno.EIO
    assert f.tell() == 0


def test_write(ftp):
    f = ftp.open("/fs/a.bin", "w")

    f.write(b"abcd")
    f.write(bytearray(b"ef"))

    requests = [c.args[0] for c in ftp.cli_write.call.call_args_list]
    assert requests == [
        FileWrite.Request(file_path="/fs/a.bin", offset=0, data=b"abcd"),
        FileWrite.Request(file_path="/fs/a.bin", offset=4, data=b"ef"),
    ]
    assert (f.tell(), f.size) == (6, 6)


def test_write_inside_the_file_keeps_its_size(ftp):
    ftp.cli_open.call.return_value.size = 100
    f = ftp.open("/fs/a.bin", "w")

    f.seek(10)
    f.write(b"abcd")

    assert ftp.cli_write.call.call_args.args[0].offset == 10
    assert (f.tell(), f.size) == (14, 100)


def test_write_fails(ftp):
    f = ftp.open("/fs/a.bin", "w")
    fail(ftp.cli_write, errno.ENOSPC)

    with pytest.raises(IOError):
        f.write(b"abcd")

    assert (f.tell(), f.size) == (0, 0)


def test_seek(ftp):
    ftp.cli_open.call.return_value.size = 100
    f = ftp.open("/fs/a.bin")

    f.seek(10)
    assert f.tell() == 10

    f.seek(5, os.SEEK_CUR)
    assert f.tell() == 15

    f.seek(-20, os.SEEK_END)
    assert f.tell() == 80

    f.seek(0, os.SEEK_SET)
    assert f.tell() == 0

    with pytest.raises(ValueError):
        f.seek(0, 42)


def test_truncate(ftp):
    f = ftp.open("/fs/a.bin", "w")

    f.truncate(16)
    ftp.cli_truncate.call.assert_called_with(
        FileTruncate.Request(file_path="/fs/a.bin", length=16)
    )

    f.truncate()
    assert ftp.cli_truncate.call.call_args.args[0].length == 0

    fail(ftp.cli_truncate, errno.EINVAL)
    with pytest.raises(IOError):
        f.truncate()


def test_listdir(ftp):
    entries = [
        FileEntry(name="log", type=FileEntry.TYPE_DIRECTORY),
        FileEntry(name="params", type=FileEntry.TYPE_FILE, size=10),
    ]
    ftp.cli_listdir.call.return_value.list = entries

    assert ftp.listdir("/fs") == entries
    ftp.cli_listdir.call.assert_called_once_with(FileList.Request(dir_path="/fs"))


@pytest.mark.parametrize(
    "method, args, client, request_",
    [
        ("listdir", ("/a",), "cli_listdir", FileList.Request(dir_path="/a")),
        ("unlink", ("/a",), "cli_unlink", FileRemove.Request(file_path="/a")),
        ("mkdir", ("/a",), "cli_mkdir", FileMakeDir.Request(dir_path="/a")),
        ("rmdir", ("/a",), "cli_rmdir", FileRemoveDir.Request(dir_path="/a")),
        (
            "rename",
            ("/a", "/b"),
            "cli_rename",
            FileRename.Request(old_path="/a", new_path="/b"),
        ),
        ("checksum", ("/a",), "cli_checksum", FileChecksum.Request(file_path="/a")),
    ],
)
def test_requests_and_errors(ftp, method, args, client, request_):
    getattr(ftp, method)(*args)

    getattr(ftp, client).call.assert_called_once_with(request_)

    fail(getattr(ftp, client), errno.EACCES)
    with pytest.raises(IOError) as ex:
        getattr(ftp, method)(*args)

    assert ex.value.errno == errno.EACCES


def test_checksum(ftp):
    ftp.cli_checksum.call.return_value.crc32 = 0xDEADBEEF

    assert ftp.checksum("/a") == 0xDEADBEEF


def test_reset_server(ftp):
    ftp.reset_server()

    ftp.cli_reset.call.assert_called_once_with(Empty.Request())
