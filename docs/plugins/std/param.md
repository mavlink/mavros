# param

- File: `mavros/src/plugins/param.cpp`
- Class: `mavros::std_plugins::ParamPlugin`
- Namespace: `mavros::std_plugins`
- Brief: Parameter manipulation plugin


Implements the
[MAVLink Parameter Protocol](https://mavlink.io/en/services/parameter.html)
and the
[Extended Parameter Protocol](https://mavlink.io/en/services/parameter_ext.html).



Parameters of both protocols are in one list. The classic list is pulled
first, then the extended one. A parameter that the device serves by both
protocols is read and written by the classic one. Extended parameters
are taken from the target component only.



MAVLink has no capability flag for the extended protocol, so the plugin
asks for the extended list once per connection, and uses the protocol
if the device answers.



The [encoding](https://mavlink.io/en/services/parameter.html#parameter-encoding)
of the values of the classic protocol comes from the capability flags
`PARAM_ENCODE_BYTEWISE` and `PARAM_ENCODE_C_CAST`. For a device that
sets none of them, it is C-cast for ArduPilot and byte-wise for others.



`PARAM_ERROR` fails a set without waiting for the timeout, and skips
an index that the device can not read while the list is pulled.



The list is pulled 10 seconds after the connection, `param_auto_pull`
switches that off. An autopilot may slow its telemetry down while it
streams the list (ArduPilot: by four times), which lasts for tens of
seconds on a slow link. A paced pull (`param_pull_interval`) reads the
classic parameters one by one instead, at most four requests at a time,
and leaves the telemetry at its rate. On a fast link it takes much
longer than the list.

## Publishers
- `~/event` [type: [mavros_msgs::msg::ParamEvent](https://docs.ros.org/en/rolling/p/mavros_msgs/msg/ParamEvent.html), qos: [ParameterEventsQoS](../qos.md#parametereventsqos "ParameterEventsQoS QoS profile")] - Parameter change notifications (new/updated/changed).
- `PSN::events` [type: [rcl_interfaces::msg::ParameterEvent](https://docs.ros.org/en/rolling/p/rcl_interfaces/msg/ParameterEvent.html), qos: [ParameterEventsQoS](../qos.md#parametereventsqos "ParameterEventsQoS QoS profile")] - Standard ROS parameter events (on /parameter_events).

## Subscribers
- None

## Services
- `~/pull` [type: [mavros_msgs::srv::ParamPull](https://docs.ros.org/en/rolling/p/mavros_msgs/srv/ParamPull.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Custom parameter services Fetch all parameters from the device (PARAM_REQUEST_LIST).
- `~/set` [type: [mavros_msgs::srv::ParamSetV2](https://docs.ros.org/en/rolling/p/mavros_msgs/srv/ParamSetV2.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Set a single parameter value (PARAM_SET).
- `PSN::get_parameters` [type: [rcl_interfaces::srv::GetParameters](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/GetParameters.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Get parameter values from the local cache.
- `PSN::get_parameter_types` [type: [rcl_interfaces::srv::GetParameterTypes](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/GetParameterTypes.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Get parameter types from the local cache.
- `PSN::set_parameters` [type: [rcl_interfaces::srv::SetParameters](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/SetParameters.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Set parameter values (PARAM_SET for each).
- `PSN::set_parameters_atomically` [type: [rcl_interfaces::srv::SetParametersAtomically](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/SetParametersAtomically.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Unsupported: device-side atomic set, always reports failure.
- `PSN::describe_parameters` [type: [rcl_interfaces::srv::DescribeParameters](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/DescribeParameters.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - Describe parameter descriptors from the local cache.
- `PSN::list_parameters` [type: [rcl_interfaces::srv::ListParameters](https://docs.ros.org/en/rolling/p/rcl_interfaces/srv/ListParameters.html), qos: [ParametersQoS](../qos.md#parametersqos "ParametersQoS QoS profile")] - List parameter names from the local cache.

## Clients
- None


## Parameters
- `param_set_timeout` [type: double, default: `param_set_timeout.seconds()`] - Timeout for a single PARAM_SET retry (seconds).
- `param_list_timeout` [type: double, default: `param_list_timeout.seconds()`] - The pull fails if no new parameter of the list comes for this time (seconds).
- `param_retries` [default: `param_retries_count`] - Number of retries before reporting a parameter operation as failed.
- `param_ext` [type: bool, default: `true`] - Use the extended parameter protocol (PARAM_EXT_*) if the device answers to it.
- `param_auto_pull` [type: bool, default: `true`] - Pull the parameter list after the connection to the device.
- `param_pull_interval` [type: double, default: `0.0`] - Paced pull: time between the requests of single parameters (seconds), 0 asks for the whole list at once.


## MAVLink Subscriptions
- [`PARAM_VALUE`](https://mavlink.io/en/messages/common.html#PARAM_VALUE) [handler: handle_param_value, dialect: common, msg_id: 22, id: `mavlink::common::msg::PARAM_VALUE::MSG_ID`]
- [`PARAM_EXT_VALUE`](https://mavlink.io/en/messages/common.html#PARAM_EXT_VALUE) [handler: handle_param_ext_value, dialect: common, msg_id: 322, id: `mavlink::common::msg::PARAM_EXT_VALUE::MSG_ID`]
- [`PARAM_EXT_ACK`](https://mavlink.io/en/messages/common.html#PARAM_EXT_ACK) [handler: handle_param_ext_ack, dialect: common, msg_id: 324, id: `mavlink::common::msg::PARAM_EXT_ACK::MSG_ID`]
- [`PARAM_ERROR`](https://mavlink.io/en/messages/common.html#PARAM_ERROR) [handler: handle_param_error, dialect: common, msg_id: 345, id: `mavlink::common::msg::PARAM_ERROR::MSG_ID`]


## MAVLink Publications
- [`PARAM_EXT_REQUEST_LIST`](https://mavlink.io/en/messages/common.html#PARAM_EXT_REQUEST_LIST) [arg: `msg`, dialect: common, msg_id: 321, id: `mavlink::common::msg::PARAM_EXT_REQUEST_LIST::MSG_ID`]
- [`PARAM_EXT_REQUEST_READ`](https://mavlink.io/en/messages/common.html#PARAM_EXT_REQUEST_READ) [arg: `msg`, dialect: common, msg_id: 320, id: `mavlink::common::msg::PARAM_EXT_REQUEST_READ::MSG_ID`]
- [`PARAM_EXT_SET`](https://mavlink.io/en/messages/common.html#PARAM_EXT_SET) [arg: `msg`, dialect: common, msg_id: 323, id: `mavlink::common::msg::PARAM_EXT_SET::MSG_ID`]
- [`PARAM_REQUEST_LIST`](https://mavlink.io/en/messages/common.html#PARAM_REQUEST_LIST) [arg: `msg`, dialect: common, msg_id: 21, id: `mavlink::common::msg::PARAM_REQUEST_LIST::MSG_ID`]
- [`PARAM_REQUEST_READ`](https://mavlink.io/en/messages/common.html#PARAM_REQUEST_READ) [arg: `msg`, dialect: common, msg_id: 20, id: `mavlink::common::msg::PARAM_REQUEST_READ::MSG_ID`]
- [`PARAM_SET`](https://mavlink.io/en/messages/common.html#PARAM_SET) [arg: `msg`, dialect: common, msg_id: 23, id: `mavlink::common::msg::PARAM_SET::MSG_ID`]
