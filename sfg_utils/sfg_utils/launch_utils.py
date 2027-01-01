from __future__ import annotations

from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field

import launch.logging
from launch import (
    Action,
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
    SomeSubstitutionsType,
)
from launch.actions import (
    ForEach,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.substitutions import FindPackageShare
from typing_extensions import override

_logger = launch.logging.get_logger(__name__)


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
        self._shared_state = self._SharedState(target_container)

    @override
    def get_sub_entities(self) -> list[LaunchDescriptionEntity]:
        return [self._entity]

    @override
    def execute(self, context: LaunchContext) -> list[LaunchDescriptionEntity]:
        return [self._redirect(entity) for entity in self._entity.visit(context) or []]

    @dataclass
    class _SharedState:
        """State that is shared with the nested actions, which use the same target."""

        target_container: SomeSubstitutionsType | ComposableNodeContainer
        replaced_containers: list[ComposableNodeContainer] = field(default_factory=list)
        event_handler_targets: list[object] = field(default_factory=list)

    # The entities whose sub-entities are visited right away. All other entities are
    # returned unchanged, as the launch system tracks e.g. processes by their action.
    _BRANCH_TYPES: tuple[type[LaunchDescriptionEntity], ...] = (
        LaunchDescription,
        ForEach,
        GroupAction,
        IncludeLaunchDescription,
        OpaqueFunction,
    )

    # 'launch' and 'launch_ros' have no public accessors for these attributes. The first
    # two are read without a default, so that a renamed attribute raises instead of
    # dropping nodes.
    _CONTAINER_DESCRIPTIONS: str = (
        "_ComposableNodeContainer__composable_node_descriptions"
    )
    _LOAD_TARGET: str = "_LoadComposableNodes__target_container"
    _EVENT_HANDLER_TARGET: str = "_OnActionEventBase__action_matcher"

    @staticmethod
    def _contains(entities: Iterable[object], entity: object) -> bool:
        return any(candidate is entity for candidate in entities)

    @staticmethod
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
            yield from RedirectComposition._iterate_sub_entities(sub_entity)

    @staticmethod
    def _warn_about_event_handler() -> None:
        _logger.warning(
            "An event handler targets a container that is redirected. It is never called, "
            "because the container is not launched."
        )

    def _redirect(self, entity: LaunchDescriptionEntity) -> LaunchDescriptionEntity:
        if isinstance(entity, ComposableNodeContainer):
            return self._replace_container(entity)

        if isinstance(entity, RedirectComposition):
            return self._create_nested(entity._entity, entity.condition)

        if isinstance(entity, self._BRANCH_TYPES):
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
            entity, self._shared_state.target_container, condition=condition
        )
        nested._shared_state = self._shared_state
        return nested

    def _replace_container(
        self, container: ComposableNodeContainer
    ) -> LoadComposableNodes:
        self._shared_state.replaced_containers.append(container)
        if self._contains(self._shared_state.event_handler_targets, container):
            self._warn_about_event_handler()

        return LoadComposableNodes(
            composable_node_descriptions=getattr(
                container, self._CONTAINER_DESCRIPTIONS
            )
            or [],
            target_container=self._shared_state.target_container,
            condition=container.condition,
        )

    def _retarget(
        self, _context: LaunchContext, load: LoadComposableNodes
    ) -> list[LaunchDescriptionEntity]:
        target = getattr(load, self._LOAD_TARGET)
        if self._contains(self._shared_state.replaced_containers, target):
            setattr(load, self._LOAD_TARGET, self._shared_state.target_container)
        return [load]

    def _warn_about_deferred_containers(self, entity: LaunchDescriptionEntity) -> None:
        if isinstance(entity, RegisterEventHandler):
            # Not every event handler has this attribute, as not all target an action.
            target = getattr(entity.event_handler, self._EVENT_HANDLER_TARGET, None)
            self._shared_state.event_handler_targets.append(target)
            if self._contains(self._shared_state.replaced_containers, target):
                self._warn_about_event_handler()

        if any(
            isinstance(sub_entity, ComposableNodeContainer)
            for sub_entity in self._iterate_sub_entities(entity)
        ):
            _logger.warning(
                f"A container created by '{type(entity).__name__}' is not redirected, "
                "because it is created later. It runs as a separate process."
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
