# -*- coding: utf-8 -*-

import click
import pytest
from click.testing import CliRunner
from mavros_msgs.srv import CommandLong, WaypointClear

import mavros.cmd
from mavros.cmd.utils import (
    AliasedGroup,
    apply_options,
    bool2int,
    check_cmd_ret,
    common_dialect,
    fault_echo,
    fault_secho,
)


@pytest.fixture
def grp():
    @click.group(cls=AliasedGroup)
    def grp():
        """Test group."""

    @grp.command("mv", aliases=["rename", "ren"])
    @click.argument("old")
    @click.argument("new")
    def move(old, new):
        """Rename a file."""
        click.echo(f"mv {old} {new}")

    @grp.command()
    def ls():
        """List files."""
        click.echo("ls")

    @grp.group(aliases=["s"])
    def sub():
        """Nested group."""

    @sub.command("show", aliases=["sh"])
    def show():
        """Show it."""
        click.echo("show")

    return grp


def invoke(group, *args):
    return CliRunner().invoke(group, args, catch_exceptions=False)


@pytest.mark.parametrize("name", ["mv", "rename", "ren"])
def test_alias_runs_the_command(grp, name):
    ret = invoke(grp, name, "a", "b")

    assert ret.exit_code == 0
    assert ret.output == "mv a b\n"


def test_command_without_aliases(grp):
    assert invoke(grp, "ls").output == "ls\n"
    assert grp.aliases == {"rename": "mv", "ren": "mv", "s": "sub"}


def test_help_lists_a_command_once_with_its_aliases(grp):
    ret = invoke(grp, "--help")

    lines = [line.strip() for line in ret.output.splitlines()]
    assert "mv (ren, rename)  Rename a file." in lines
    assert "sub (s)           Nested group." in lines
    assert "ls                List files." in lines
    assert not any(line.startswith(("rename", "ren ")) for line in lines)


def test_usage_names_the_command_not_the_alias(grp):
    ret = invoke(grp, "rename", "--help")

    assert ret.exit_code == 0
    assert "mv [OPTIONS] OLD NEW" in ret.output


def test_unknown_command(grp):
    ret = invoke(grp, "nope")

    assert ret.exit_code == 2
    assert "No such command 'nope'" in ret.output


def test_nested_group_has_aliases_too(grp):
    assert isinstance(grp.commands["sub"], AliasedGroup)
    assert invoke(grp, "s", "sh").output == "show\n"
    assert invoke(grp, "sub", "show").output == "show\n"


def test_alias_cannot_shadow_a_command(grp):
    with pytest.raises(ValueError, match="already used: ls"):
        grp.add_aliases("mv", ["ls"])


def test_alias_cannot_be_given_to_two_commands(grp):
    with pytest.raises(ValueError, match="already used: rename"):
        grp.add_aliases("ls", ["rename"])

    # the same alias for the same command is not an error
    grp.add_aliases("mv", ["rename"])


def test_alias_needs_a_command(grp):
    with pytest.raises(ValueError, match="No such command: nope"):
        grp.add_aliases("nope", ["n"])


def test_mav_groups_support_aliases():
    assert isinstance(mavros.cmd.cli, AliasedGroup)
    for name in ("cmd", "ftp", "param", "safety", "sys", "wp"):
        assert isinstance(mavros.cmd.cli.commands[name], AliasedGroup), name


@pytest.mark.parametrize("func", [fault_echo, fault_secho])
def test_fault_echo(func):
    @click.command()
    @click.pass_context
    def cmd(ctx):
        func(ctx, "it failed")

    ret = invoke(cmd)

    assert ret.exit_code == 1
    assert "it failed" in ret.output


class Verbose:
    def __init__(self, verbose):
        self.verbose = verbose


def run_check_cmd_ret(ret, verbose=False):
    @click.command()
    @click.pass_context
    def cmd(ctx):
        check_cmd_ret(ctx, Verbose(verbose), ret)

    return invoke(cmd)


def test_check_cmd_ret_success_is_silent():
    ret = run_check_cmd_ret(CommandLong.Response(success=True, result=0))

    assert ret.exit_code == 0
    assert ret.output == ""


def test_check_cmd_ret_verbose():
    ret = run_check_cmd_ret(CommandLong.Response(success=True, result=0), True)

    assert ret.exit_code == 0
    assert ret.output.startswith("Command done. ACK: 0")
    if common_dialect is not None:
        assert "(MAV_RESULT_ACCEPTED)" in ret.output


def test_check_cmd_ret_failure():
    ret = run_check_cmd_ret(CommandLong.Response(success=False, result=4))

    assert ret.exit_code == 1
    assert ret.output.startswith("Request failed. Check mavros logs. ACK: 4")
    if common_dialect is not None:
        assert "(MAV_RESULT_FAILED)" in ret.output


def test_check_cmd_ret_unknown_result():
    ret = run_check_cmd_ret(CommandLong.Response(success=False, result=250))

    assert ret.exit_code == 1
    assert "ACK: 250" in ret.output


def test_check_cmd_ret_response_without_result():
    ret = run_check_cmd_ret(WaypointClear.Response(success=True), True)
    assert ret.output == "Request done.\n"

    ret = run_check_cmd_ret(WaypointClear.Response(success=False))
    assert ret.exit_code == 1
    assert ret.output == "Request failed. Check mavros logs.\n"


def test_bool2int():
    assert bool2int(True) == 1
    assert bool2int(False) == 0


def test_apply_options_keeps_the_order():
    @click.command()
    def cmd(first, second):
        click.echo(f"{first} {second}")

    cmd = apply_options(
        cmd.callback,
        click.command(),
        click.argument("first"),
        click.argument("second"),
    )

    assert invoke(cmd, "1", "2").output == "1 2\n"
