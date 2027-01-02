from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
from unittest.mock import MagicMock

import pytest
from launch import (
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
    LaunchService,
)
from launch.actions import (
    ExecuteProcess,
    ForEach,
    GroupAction,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from sfg_utils.launch_utils import RedirectComposition

from sfg_utils import launch_utils

TARGET = "/target"
LOAD_DESCRIPTIONS_ATTRIBUTE = "_LoadComposableNodes__composable_node_descriptions"

CHILD_LAUNCH_FILE = """
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration
from launch_ros.actions import ComposableNodeContainer


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("argument"),
            SetLaunchConfiguration("child_only", "true"),
            ComposableNodeContainer(
                name="child", namespace="", package="package", executable="executable"
            ),
        ]
    )
"""

EVENT_HANDLER_LAUNCH_FILE = """
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    actions = [SetLaunchConfiguration("result", LaunchConfiguration("argument"))]
    argument = DeclareLaunchArgument("argument", default_value="value")
    if {uses_on_exit}:
        return LaunchDescription(
            [argument, ExecuteProcess(cmd=["true"], on_exit=actions)]
        )

    process = ExecuteProcess(cmd=["true"])
    handler = OnProcessExit(target_action=process, on_exit=actions)
    return LaunchDescription([argument, RegisterEventHandler(handler), process])
"""


def _create_node() -> ComposableNode:
    return ComposableNode(package="package", plugin="Plugin", name="node")


def _create_container(
    *nodes: ComposableNode, condition: IfCondition | None = None
) -> ComposableNodeContainer:
    return ComposableNodeContainer(
        name="child",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=list(nodes),
        condition=condition,
    )


def _visit(
    entity: LaunchDescriptionEntity, context: LaunchContext | None = None
) -> Iterator[LaunchDescriptionEntity]:
    """Visit an entity like the launch system, but do not run or load any nodes."""
    context = context or LaunchContext()
    if isinstance(entity, (Node, LoadComposableNodes)):
        if entity.condition is None or entity.condition.evaluate(context):
            yield entity
        return
    for sub_entity in entity.visit(context) or []:
        yield from _visit(sub_entity, context)


def _get_loaded(
    entity: LaunchDescriptionEntity,
) -> list[tuple[object, list[ComposableNode]]]:
    """Return the target and the nodes of each load action, and expect no other node."""
    load_actions = list(_visit(entity))
    assert all(
        isinstance(load_action, LoadComposableNodes) for load_action in load_actions
    )
    return [
        (
            getattr(load_action, RedirectComposition._TARGET_CONTAINER_ATTRIBUTE),
            getattr(load_action, LOAD_DESCRIPTIONS_ATTRIBUTE),
        )
        for load_action in load_actions
    ]


@pytest.fixture
def warning(monkeypatch: pytest.MonkeyPatch) -> MagicMock:
    warning = MagicMock()
    monkeypatch.setattr(launch_utils, "_logger", MagicMock(warning=warning))
    return warning


def test_private_attributes_exist() -> None:
    node = _create_node()
    container = _create_container(node)
    load_action = LoadComposableNodes(
        composable_node_descriptions=[node], target_container=container
    )
    handler = OnProcessStart(target_action=container, on_start=[])
    process = ExecuteProcess(cmd=["true"], on_exit=[container])

    assert getattr(container, RedirectComposition._NODE_DESCRIPTIONS_ATTRIBUTE) == [
        node
    ]
    assert (
        getattr(load_action, RedirectComposition._TARGET_CONTAINER_ATTRIBUTE)
        is container
    )
    assert getattr(handler, RedirectComposition._TARGET_ACTION_ATTRIBUTE) is container
    assert getattr(process, RedirectComposition._ON_EXIT_ATTRIBUTE) == [container]


@pytest.mark.parametrize("nesting", ["none", "group", "function", "for_each"])
def test_containers_are_replaced(nesting: str) -> None:
    node = _create_node()
    container = _create_container(node)
    entity = {
        "none": container,
        "group": GroupAction([GroupAction([container])]),
        "function": OpaqueFunction(function=lambda _: [container]),
        "for_each": ForEach("{i: 1}", function=lambda i: [container]),
    }[nesting]

    redirect = RedirectComposition(LaunchDescription([entity]), TARGET)

    assert _get_loaded(redirect) == [(TARGET, [node])]


@pytest.mark.parametrize("is_nested", [False, True])
def test_directly_passed_container_is_replaced(is_nested: bool) -> None:
    node = _create_node()
    entity = _create_container(node)
    if is_nested:
        entity = RedirectComposition(entity, "/inner")

    redirect = RedirectComposition(entity, TARGET)

    assert _get_loaded(redirect) == [(TARGET, [node])]


def test_other_entities_are_kept() -> None:
    node = Node(package="package", executable="executable")
    redirect = RedirectComposition(LaunchDescription([node]), TARGET)

    assert list(_visit(redirect)) == [node]


def test_condition_of_container_is_kept() -> None:
    container = _create_container(_create_node(), condition=IfCondition("false"))
    redirect = RedirectComposition(LaunchDescription([container]), TARGET)

    assert _get_loaded(redirect) == []


@pytest.mark.parametrize("condition", ["true", "false"])
def test_nested_redirect_uses_outermost_target(condition: str) -> None:
    node = _create_node()
    middle = _create_container()
    inner = RedirectComposition(
        LaunchDescription([_create_container(node)]),
        middle,
        condition=IfCondition(condition),
    )
    redirect = RedirectComposition(LaunchDescription([middle, inner]), TARGET)

    expected = [(TARGET, [node])] if condition == "true" else []
    assert _get_loaded(redirect) == [(TARGET, []), *expected]


def test_load_into_replaced_container_is_retargeted() -> None:
    node = _create_node()
    container = _create_container()
    load_action = LoadComposableNodes(
        composable_node_descriptions=[node], target_container=container
    )
    redirect = RedirectComposition(
        LaunchDescription([GroupAction([container]), load_action]), TARGET
    )

    assert _get_loaded(redirect) == [(TARGET, []), (TARGET, [node])]


def test_load_into_other_container_keeps_its_target() -> None:
    node = _create_node()
    load_action = LoadComposableNodes(
        composable_node_descriptions=[node], target_container="/other"
    )
    redirect = RedirectComposition(LaunchDescription([load_action]), TARGET)

    assert _get_loaded(redirect) == [("/other", [node])]


def test_container_of_timer_is_replaced() -> None:
    node = _create_node()
    timer = TimerAction(period=1.0, actions=[GroupAction([_create_container(node)])])

    entities = RedirectComposition(timer, TARGET).execute(LaunchContext())

    assert entities == [timer]
    handled = OpaqueFunction(function=timer.handle)
    assert _get_loaded(handled) == [(TARGET, [node])]


@pytest.mark.parametrize("is_function", [False, True])
def test_container_of_event_handler_is_replaced(is_function: bool) -> None:
    node = _create_node()
    container = _create_container(node)
    handler = OnProcessStart(
        on_start=(lambda event, context: container) if is_function else [container]
    )
    registration = RegisterEventHandler(handler)

    entities = RedirectComposition(registration, TARGET).execute(LaunchContext())

    assert entities == [registration]
    handled = OpaqueFunction(
        function=lambda context: handler.handle(MagicMock(), context)
    )
    assert _get_loaded(handled) == [(TARGET, [node])]


@pytest.mark.parametrize("is_function", [False, True])
def test_container_of_on_exit_is_replaced(is_function: bool) -> None:
    node = _create_node()
    container = _create_container(node)
    process = ExecuteProcess(
        cmd=["true"],
        on_exit=(lambda event, context: container) if is_function else [container],
    )

    entities = RedirectComposition(process, TARGET).execute(LaunchContext())

    assert entities == [process]
    on_exit = getattr(process, RedirectComposition._ON_EXIT_ATTRIBUTE)
    handled = OpaqueFunction(function=lambda context: on_exit(MagicMock(), context))
    assert _get_loaded(handled) == [(TARGET, [node])]


@pytest.mark.parametrize("is_cancelled", [False, True])
def test_timer_can_be_cancelled(is_cancelled: bool) -> None:
    fired = []
    timer = TimerAction(
        period=0.1, actions=[OpaqueFunction(function=lambda _: fired.append(True))]
    )
    service = LaunchService()
    service.include_launch_description(
        LaunchDescription([RedirectComposition(LaunchDescription([timer]), TARGET)])
    )
    if is_cancelled:
        service.include_launch_description(
            LaunchDescription([OpaqueFunction(function=lambda _: timer.cancel())])
        )

    assert service.run() == 0
    assert fired == ([] if is_cancelled else [True])


@pytest.mark.parametrize("handler_first", [True, False])
def test_event_handler_of_replaced_container_logs_warning(
    warning: MagicMock, handler_first: bool
) -> None:
    container = _create_container()
    handler = RegisterEventHandler(
        OnProcessStart(target_action=container, on_start=[LogInfo(msg="Started.")])
    )
    entities = [handler, container] if handler_first else [container, handler]

    list(_visit(RedirectComposition(LaunchDescription(entities), TARGET)))

    warning.assert_called_once()


def test_event_handler_of_other_node_logs_no_warning(warning: MagicMock) -> None:
    node = Node(package="package", executable="executable")
    handler = RegisterEventHandler(
        OnProcessStart(target_action=node, on_start=[LogInfo(msg="Started.")])
    )
    entities = [handler, node, _create_container(_create_node())]

    list(_visit(RedirectComposition(LaunchDescription(entities), TARGET)))

    warning.assert_not_called()


@pytest.fixture
def launch_file(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    launch_file = tmp_path / "launch" / "child.launch.py"
    launch_file.parent.mkdir()
    launch_file.write_text(CHILD_LAUNCH_FILE)
    monkeypatch.setattr(launch_utils, "FindPackageShare", lambda _: str(tmp_path))
    return launch_file


@pytest.mark.parametrize("is_grouped", [False, True])
def test_launch_file_is_scoped_only_by_group(
    launch_file: Path, is_grouped: bool
) -> None:
    context = LaunchContext()
    redirect = RedirectComposition.from_launch_file(
        "package", launch_file.name, TARGET, launch_arguments=[("argument", "value")]
    )
    entity = GroupAction([redirect]) if is_grouped else redirect

    arguments = LaunchDescription([entity]).get_launch_arguments()
    assert [argument.name for argument in arguments] == ["argument"]
    load_actions = list(_visit(entity, context))
    assert [type(load_action) for load_action in load_actions] == [LoadComposableNodes]
    expected = {} if is_grouped else {"argument": "value", "child_only": "true"}
    assert context.launch_configurations == expected


@pytest.mark.parametrize("uses_on_exit", [False, True])
def test_event_handler_of_launch_file_can_use_its_arguments(
    launch_file: Path, uses_on_exit: bool
) -> None:
    launch_file.write_text(EVENT_HANDLER_LAUNCH_FILE.format(uses_on_exit=uses_on_exit))
    service = LaunchService()
    service.include_launch_description(
        LaunchDescription(
            [RedirectComposition.from_launch_file("package", launch_file.name, TARGET)]
        )
    )

    assert service.run() == 0
    assert service.context.launch_configurations["result"] == "value"
