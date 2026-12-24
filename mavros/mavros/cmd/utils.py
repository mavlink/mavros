# -*- coding: utf-8 -*-
# vim:set ts=4 sw=4 et:
#
# Copyright 2021 Vladimir Ermakov.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
"""Utilities for cli."""

import functools
import typing

import click

try:
    import pymavlink.dialects.v20.common as common_dialect
except ImportError:
    common_dialect = None


class AliasedGroup(click.Group):
    """
    Group of commands that may have aliases.

    An alias is another name of the command, the command itself is listed once:

        @group.command("mv", aliases=["rename"])

    Groups made by ``@group.group()`` support aliases too.
    """

    group_class = type

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.aliases: typing.Dict[str, str] = {}

    def add_aliases(self, name: str, aliases: typing.Iterable[str]):
        """Give more names to the command that is known as name."""
        if name not in self.commands:
            raise ValueError(f"No such command: {name}")

        for alias in aliases:
            if alias in self.commands or self.aliases.get(alias, name) != name:
                raise ValueError(f"Alias is already used: {alias}")

            self.aliases[alias] = name

    def _with_aliases(self, result, aliases: typing.Iterable[str]):
        # no aliases: also covers the form without parentheses, @group.command
        if not aliases:
            return result

        def decorator(f):
            cmd = result(f)
            self.add_aliases(cmd.name, aliases)
            return cmd

        return decorator

    def command(self, *args, aliases: typing.Iterable[str] = (), **kwargs):
        return self._with_aliases(super().command(*args, **kwargs), aliases)

    def group(self, *args, aliases: typing.Iterable[str] = (), **kwargs):
        return self._with_aliases(super().group(*args, **kwargs), aliases)

    def get_command(self, ctx, cmd_name):
        return super().get_command(ctx, self.aliases.get(cmd_name, cmd_name))

    def resolve_command(self, ctx, args):
        # usage and error messages name the command, not the alias
        cmd_name, cmd, args = super().resolve_command(ctx, args)
        return self.aliases.get(cmd_name, cmd_name), cmd, args

    def format_commands(self, ctx, formatter):
        rows = []
        for name in self.list_commands(ctx):
            cmd = self.get_command(ctx, name)
            if cmd is None or cmd.hidden:
                continue

            aliases = sorted(a for a, n in self.aliases.items() if n == name)
            if aliases:
                name = f"{name} ({', '.join(aliases)})"

            rows.append((name, cmd))

        if not rows:
            return

        limit = formatter.width - 6 - max(len(name) for name, _ in rows)
        with formatter.section("Commands"):
            formatter.write_dl(
                [(name, cmd.get_short_help_str(limit)) for name, cmd in rows]
            )


def fault_echo(ctx, *args, **kwargs):
    kwargs["err"] = True
    click.echo(*args, **kwargs)
    ctx.exit(1)


def fault_secho(ctx, *args, **kwargs):
    kwargs["err"] = True
    click.secho(*args, **kwargs)
    ctx.exit(1)


def check_cmd_ret(ctx, client, ret):
    # NOTE(vooon): APM returns MAV_RESULT

    # https://mavlink.io/en/messages/common.html#MAV_CMD_ACK
    # ename = 'MAV_CMD_ACK'
    # https://mavlink.io/en/messages/common.html#MAV_RESULT
    ename = "MAV_RESULT"

    ackstr = ""
    if hasattr(ret, "result"):
        if common_dialect is not None:
            ack = common_dialect.enums[ename].get(
                ret.result, common_dialect.EnumEntry("unknown", "")
            )
            ackstr = f" ACK: {ret.result} ({ack.name})"
        else:
            ackstr = f" ACK: {ret.result}"

    if not ret.success:
        fault_echo(ctx, f"Request failed. Check mavros logs.{ackstr}")

    if client.verbose:
        if hasattr(ret, "result"):
            click.echo(f"Command done.{ackstr}")
        else:
            click.echo("Request done.")


def bool2int(b: bool) -> int:
    """
    Convert bool to 1 or 0.

    I had an exception "TypeError: 'bool' object is not iterable"
    for code like int(confirmation).

    Why? Who knows...
    """
    if b:
        return 1
    return 0


def apply_options(
    func: typing.Callable, *opts: typing.List[typing.Callable]
) -> typing.Callable:
    """Apply several click.option to the same function."""
    return functools.reduce(lambda x, opt: opt(x), reversed(opts), func)
