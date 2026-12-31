from __future__ import annotations

import warnings
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from pathlib import Path

import launch.logging
from ament_index_python.packages import get_package_share_directory
from launch import (
    Action,
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
    SomeSubstitutionsType,
)
from launch.actions import (
    DeclareLaunchArgument,
    ForEach,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.launch_description_sources.python_launch_file_utilities import (
    get_launch_description_from_python_launch_file,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from typing_extensions import override

# The entities whose sub-entities are visited right away. All other entities are
# returned unchanged, as the launch system tracks e.g. processes by their action.
_BRANCH_TYPES = (
    LaunchDescription,
    ForEach,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)

# 'launch' and 'launch_ros' have no public accessors for these attributes. The first two
# are read without a default, so that a renamed attribute raises instead of dropping
# nodes.
_CONTAINER_DESCRIPTIONS = "_ComposableNodeContainer__composable_node_descriptions"
_LOAD_TARGET = "_LoadComposableNodes__target_container"
_EVENT_HANDLER_TARGET = "_OnActionEventBase__action_matcher"

_logger = launch.logging.get_logger(__name__)


@dataclass
class _Redirection:
    """State that is shared by all actions which redirect into the same container."""

    target_container: SomeSubstitutionsType | ComposableNodeContainer
    replaced_containers: list[ComposableNodeContainer] = field(default_factory=list)
    event_handler_targets: list[object] = field(default_factory=list)


class RedirectComposition(Action):
    """Visit an entity normally, but load its composable nodes into another container.

    Each `ComposableNodeContainer` which the entity creates is replaced by a
    `LoadComposableNodes` action. The settings of a replaced container, such as its
    executable, parameters and arguments, are ignored in favor of the target container.
    A `RedirectComposition` inside the entity is redirected as well, so the outermost
    target container is used.

    Containers that are created later, i.e. by a timer or an event handler, are not
    replaced. A warning is logged for them, unless a function creates them.
    """

    def __init__(
        self,
        entity: LaunchDescriptionEntity,
        target_container: SomeSubstitutionsType | ComposableNodeContainer,
        *,
        condition: launch.Condition | None = None,
    ) -> None:
        """Create a RedirectComposition action.

        Args:
            entity: The entity to visit, e.g. an `IncludeLaunchDescription`.
            target_container: The container to load the composable nodes into, or its
                fully qualified name. A container has to be launched before this action.
            condition: The condition under which the entity is visited.
        """
        super().__init__(condition=condition)
        self._entity = entity
        self._redirection = _Redirection(target_container)

    @override
    def get_sub_entities(self) -> list[LaunchDescriptionEntity]:
        return [self._entity]

    @override
    def execute(self, context: LaunchContext) -> list[LaunchDescriptionEntity]:
        return [self._redirect(entity) for entity in self._entity.visit(context) or []]

    def _redirect(self, entity: LaunchDescriptionEntity) -> LaunchDescriptionEntity:
        if isinstance(entity, ComposableNodeContainer):
            return self._replace_container(entity)

        if isinstance(entity, RedirectComposition):
            return self._create_nested(entity._entity, entity.condition)

        if isinstance(entity, _BRANCH_TYPES):
            return self._create_nested(entity)

        if isinstance(entity, LoadComposableNodes):
            # The target may be created by a preceding entity that is not visited yet.
            return OpaqueFunction(function=self._retarget, args=[entity])

        self._warn_about_deferred_containers(entity)
        return entity

    def _create_nested(
        self,
        entity: LaunchDescriptionEntity,
        condition: launch.Condition | None = None,
    ) -> RedirectComposition:
        nested = RedirectComposition(
            entity, self._redirection.target_container, condition=condition
        )
        nested._redirection = self._redirection
        return nested

    def _replace_container(
        self, container: ComposableNodeContainer
    ) -> LoadComposableNodes:
        self._redirection.replaced_containers.append(container)
        if _contains(self._redirection.event_handler_targets, container):
            _warn_about_event_handler()

        return LoadComposableNodes(
            composable_node_descriptions=getattr(container, _CONTAINER_DESCRIPTIONS)
            or [],
            target_container=self._redirection.target_container,
            condition=container.condition,
        )

    def _retarget(
        self, _context: LaunchContext, load: LoadComposableNodes
    ) -> list[LaunchDescriptionEntity]:
        target = getattr(load, _LOAD_TARGET)
        if _contains(self._redirection.replaced_containers, target):
            setattr(load, _LOAD_TARGET, self._redirection.target_container)
        return [load]

    def _warn_about_deferred_containers(self, entity: LaunchDescriptionEntity) -> None:
        if isinstance(entity, RegisterEventHandler):
            # Not every event handler has this attribute, as not all target an action.
            target = getattr(entity.event_handler, _EVENT_HANDLER_TARGET, None)
            self._redirection.event_handler_targets.append(target)
            if _contains(self._redirection.replaced_containers, target):
                _warn_about_event_handler()

        if any(
            isinstance(sub_entity, ComposableNodeContainer)
            for sub_entity in _iterate_sub_entities(entity)
        ):
            _logger.warning(
                f"A container created by '{type(entity).__name__}' is not redirected, "
                "because it is created later. It runs as a separate process."
            )


def _contains(entities: Iterable[object], entity: object) -> bool:
    return any(candidate is entity for candidate in entities)


def _iterate_sub_entities(
    entity: LaunchDescriptionEntity,
) -> Iterator[LaunchDescriptionEntity]:
    sub_entities = [
        *entity.describe_sub_entities(),
        *(
            sub_entity
            for _, conditional_sub_entities in entity.describe_conditional_sub_entities()
            for sub_entity in conditional_sub_entities
        ),
    ]
    for sub_entity in sub_entities:
        yield sub_entity
        yield from _iterate_sub_entities(sub_entity)


def _warn_about_event_handler() -> None:
    _logger.warning(
        "An event handler targets a container that is redirected. It is never called, "
        "because the container is not launched."
    )


def include_into_container(
    package_name: str,
    launch_file: str,
    target_container: SomeSubstitutionsType | ComposableNodeContainer,
    *,
    launch_arguments: Iterable[tuple[SomeSubstitutionsType, SomeSubstitutionsType]]
    | None = None,
) -> RedirectComposition:
    """Include a launch file, but load its composable nodes into another container.

    The launch configurations of the parent are visible to the launch file, but changes
    made by the launch file do not affect the parent.

    Args:
        package_name: The package that contains the launch file.
        launch_file: The path of the launch file, relative to the `launch` directory.
        target_container: See `RedirectComposition`.
        launch_arguments: The launch arguments to pass to the launch file.
    """
    include = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package_name), "launch", launch_file]),
        launch_arguments=launch_arguments,
    )
    return RedirectComposition(GroupAction([include]), target_container)


@dataclass(frozen=True)
class LaunchDescriptionEntities:
    nodes: list[Node]
    composable_nodes: list[ComposableNode]
    launch_arguments: list[DeclareLaunchArgument]
    other_entities: list[LaunchDescriptionEntity]


def get_launch_description_entities(
    package_name: str,
    launch_file: str,
) -> LaunchDescriptionEntities:
    """Load a launch file and sort its top-level entities by type.

    Deprecated: Use `include_into_container` instead. This function does not find nested
    entities, and callers have to handle `other_entities` themselves.
    """
    warnings.warn(
        "'get_launch_description_entities' is deprecated, use 'include_into_container' "
        "instead.",
        DeprecationWarning,
        stacklevel=2,
    )

    path = Path(get_package_share_directory(package_name)) / "launch" / launch_file
    launch_description = get_launch_description_from_python_launch_file(path.as_posix())

    nodes: list[Node] = []
    composable_nodes: list[ComposableNode] = []
    launch_arguments: list[DeclareLaunchArgument] = []
    other_entities: list[LaunchDescriptionEntity] = []

    for entity in launch_description.entities:
        if isinstance(entity, ComposableNodeContainer):
            descriptions = getattr(
                # Using name mangling to access the private member __composable_node_descriptions.
                entity,
                "_ComposableNodeContainer__composable_node_descriptions",
                [],
            )
            composable_nodes.extend(descriptions)
        elif isinstance(entity, Node):
            nodes.append(entity)
        elif isinstance(entity, DeclareLaunchArgument):
            launch_arguments.append(entity)
        else:
            other_entities.append(entity)

    return LaunchDescriptionEntities(
        nodes,
        composable_nodes,
        launch_arguments,
        other_entities,
    )
