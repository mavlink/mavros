# vim:set ts=4 sw=4 et:
#
# Copyright 2014,2021 Vladimir Ermakov.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
"""mav sys command."""

import threading
import typing

import click
from mavros_msgs.msg import State, VehicleInfo
from mavros_msgs.srv import MessageInterval, SetMode, StreamRate, VehicleInfoGet

from . import cli, pass_client
from .utils import apply_options, common_dialect, fault_echo


@cli.group()
@pass_client
def sys(client):
    """Tool to query and configure the MAVLink device."""


@sys.command()
@click.option("-b", "--base-mode", type=int, default=0, help="Base mode code.")
@click.option(
    "-c",
    "--custom-mode",
    type=str,
    default="",
    help="Custom mode string (same as in ~/state topic)",
)
@pass_client
@click.pass_context
def mode(ctx, client, base_mode, custom_mode):
    """Set mode."""
    custom_mode = custom_mode.upper()

    done_evt = threading.Event()

    def state_cb(state: State):
        client.verbose_echo(f"Current mode: {state.mode}")
        if state.mode == custom_mode:
            click.echo("Mode changed.")
            done_evt.set()

    if custom_mode != "" and not custom_mode.isdigit():
        # with correct custom mode we can wait until it changes
        client.system.subscribe_state(state_cb)
    else:
        done_evt.set()

    req = SetMode.Request(base_mode=base_mode, custom_mode=custom_mode)
    ret = client.system.cli_set_mode.call(req)

    if not ret.mode_sent:
        fault_echo(ctx, "Request failed. Check mavros logs")

    if not done_evt.wait(5):
        fault_echo(ctx, "Timed out!")


def _add_rate_options(*options: typing.List[str]):
    opts = [
        click.option(
            f"--{option.lower().replace(' ', '-')}",
            type=int,
            metavar="RATE",
            default=None,
            help=f"{option} stream",
        )
        for option in options
    ]

    def wrap(f):
        return apply_options(f, *opts)

    return wrap


@sys.command()
@_add_rate_options(
    "All",
    "Raw sensors",
    "Ext status",
    "RC channels",
    "Raw controller",
    "Position",
    "Extra1",
    "Extra2",
    "Extra3",
)
@click.option(
    "--stream-id",
    type=int,
    nargs=2,
    metavar="ID, RATE",
    default=None,
    help="custom stream stream",
)
@pass_client
@click.pass_context
def rate(
    ctx,
    client,
    all,  # noqa A002
    raw_sensors,
    ext_status,
    rc_channels,
    raw_controller,
    position,
    extra1,
    extra2,
    extra3,
    stream_id,
):
    """Set stream rate."""
    _ = 1  # yapf

    def set_rate(rate_arg: typing.Optional[int], id_: int):
        if rate_arg is None:
            return

        req = StreamRate.Request(
            stream_id=id_,
            message_rate=rate_arg,
            on_off=(rate_arg != 0),
        )
        client.system.cli_set_stream_rate.call(req)

    set_rate(all, StreamRate.Request.STREAM_ALL)
    set_rate(raw_sensors, StreamRate.Request.STREAM_RAW_SENSORS)
    set_rate(ext_status, StreamRate.Request.STREAM_EXTENDED_STATUS)
    set_rate(rc_channels, StreamRate.Request.STREAM_RC_CHANNELS)
    set_rate(raw_controller, StreamRate.Request.STREAM_RAW_CONTROLLER)
    set_rate(position, StreamRate.Request.STREAM_POSITION)
    set_rate(extra1, StreamRate.Request.STREAM_EXTRA1)
    set_rate(extra2, StreamRate.Request.STREAM_EXTRA2)
    set_rate(extra3, StreamRate.Request.STREAM_EXTRA3)

    if stream_id:
        set_rate(stream_id[1], stream_id[0])


@sys.command()
@click.option("--id", type=int, metavar="MSGID", required=True, help="message id")
@click.option("--rate", type=float, metavar="RATE", required=True, help="message rate")
@pass_client
@click.pass_context
def message_interval(ctx, client, id, rate):  # noqa A002
    """Set message interval."""
    req = MessageInterval.Request(message_id=id, message_rate=rate)
    ret = client.system.cli_set_message_interval.call(req)

    if not ret.success:
        fault_echo(ctx, "Request failed. Check mavros logs")


def _enum_text(enum_name: str, value: int) -> str:
    if common_dialect is not None:
        enum = common_dialect.enums.get(enum_name)
        if enum is not None:
            entry = enum.get(value)
            if entry is not None:
                return f"{value} ({entry.name})"
    return f"{value}"


def _available_text(available: int) -> str:
    names = []
    if available & VehicleInfo.HAVE_INFO_HEARTBEAT:
        names.append("heartbeat")
    if available & VehicleInfo.HAVE_INFO_AUTOPILOT_VERSION:
        names.append("autopilot_version")
    unknown = available & ~(
        VehicleInfo.HAVE_INFO_HEARTBEAT | VehicleInfo.HAVE_INFO_AUTOPILOT_VERSION
    )
    if unknown:
        names.append(f"0x{unknown:x}")
    return ", ".join(names) if names else "0x0"


def _echo_vehicle_info(vehicle: VehicleInfo):
    click.echo(f"Vehicle {vehicle.sysid}.{vehicle.compid}")
    click.echo(f"  available_info: {_available_text(vehicle.available_info)}")
    if vehicle.available_info & VehicleInfo.HAVE_INFO_HEARTBEAT:
        click.echo(f"  autopilot: {_enum_text('MAV_AUTOPILOT', vehicle.autopilot)}")
        click.echo(f"  type: {_enum_text('MAV_TYPE', vehicle.type)}")
        click.echo(f"  system_status: {_enum_text('MAV_STATE', vehicle.system_status)}")
        click.echo(f"  mode: {vehicle.mode}")
        click.echo(f"  mode_id: {vehicle.mode_id}")
        click.echo(f"  base_mode: {vehicle.base_mode}")
        click.echo(f"  custom_mode: {vehicle.custom_mode}")
    if vehicle.available_info & VehicleInfo.HAVE_INFO_AUTOPILOT_VERSION:
        click.echo(f"  capabilities: 0x{vehicle.capabilities:016x}")
        click.echo(f"  flight_sw_version: 0x{vehicle.flight_sw_version:08x}")
        click.echo(f"  middleware_sw_version: 0x{vehicle.middleware_sw_version:08x}")
        click.echo(f"  os_sw_version: 0x{vehicle.os_sw_version:08x}")
        click.echo(f"  board_version: 0x{vehicle.board_version:08x}")
        click.echo(f"  flight_custom_version: {vehicle.flight_custom_version}")
        click.echo(f"  vendor_id: 0x{vehicle.vendor_id:04x}")
        click.echo(f"  product_id: 0x{vehicle.product_id:04x}")
        click.echo(f"  uid: 0x{vehicle.uid:016x}")


@sys.command()
@click.option("--all", "all_vehicles", is_flag=True, help="Query all known vehicles.")
@click.option(
    "--system-id",
    type=click.IntRange(0, 255),
    default=None,
    metavar="ID",
    help="System ID, the current target by default.",
)
@click.option(
    "--component-id",
    type=click.IntRange(0, 255),
    default=None,
    metavar="ID",
    help="Component ID, with --system-id only. The autopilot (1) by default.",
)
@pass_client
@click.pass_context
def vehicle_info(ctx, client, all_vehicles, system_id, component_id):
    """Query vehicle information."""
    if all_vehicles and (system_id is not None or component_id is not None):
        raise click.UsageError(
            "--all cannot be combined with --system-id or --component-id"
        )

    # the service takes the current target only when both ids are 0,
    # a single id would ask for a vehicle that does not exist
    if not system_id:
        if component_id:
            raise click.UsageError("--component-id needs --system-id")
        system_id = component_id = 0
    elif component_id is None:
        component_id = 1  # MAV_COMP_ID_AUTOPILOT1

    req = VehicleInfoGet.Request(
        sysid=system_id, compid=component_id, get_all=all_vehicles
    )
    ret = client.system.cli_get_vehicle_info.call(req)

    if not ret.success or not ret.vehicles:
        if system_id:
            fault_echo(ctx, f"Vehicle {system_id}.{component_id} is not known")
        else:
            fault_echo(ctx, "No vehicle information yet")

    for index, vehicle in enumerate(ret.vehicles):
        if index:
            click.echo()
        _echo_vehicle_info(vehicle)
