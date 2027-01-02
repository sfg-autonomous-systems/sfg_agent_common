from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass, field

import launch.logging
from launch import (
    Action,
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
    SomeEntitiesType,
    SomeSubstitutionsType,
)
from launch.actions import (
    ExecuteLocal,
    ForEach,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handler import BaseEventHandler
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.substitutions import FindPackageShare
from typing_extensions import override

_logger = launch.logging.get_logger(__name__)


class RedirectComposition(Action):
    """Visit an entity normally, but load its composable nodes into another container.

    Each ComposableNodeContainer which the entity creates is replaced by a
    LoadComposableNodes action. The settings of a replaced container, such as its
    executable, parameters and arguments, are ignored in favor of the target container.
    A RedirectComposition inside the entity is redirected as well, so the outermost
    target container is used.

    LoadComposableNodes actions that target a replaced container are redirected only if
    they refer to it by object. If they use its name, their nodes are never loaded,
    because that container is not launched. Names of other containers work as usual.

    Containers that are created later, i.e. by a timer, an event handler or 'on_exit' of
    a process, are replaced as well.
    """

    @dataclass
    class _SharedState:
        """State that is shared with the nested actions, which use the same target."""

        target_container: SomeSubstitutionsType | ComposableNodeContainer
        replaced_containers: list[ComposableNodeContainer] = field(default_factory=list)
        event_handler_targets: list[ComposableNodeContainer] = field(
            default_factory=list
        )

    # Visiting these entities returns the entities that launch visits next, so
    # containers among them can be replaced. Others must not be wrapped. Otherwise,
    # launch does not notice that a process or timer is still running, and may exit too
    # early.
    _TRAVERSED_TYPES: tuple[type[LaunchDescriptionEntity], ...] = (
        LaunchDescription,
        ForEach,
        GroupAction,
        IncludeLaunchDescription,
        OpaqueFunction,
    )

    # 'launch' and 'launch_ros' have no public accessors for these attributes.
    _NODE_DESCRIPTIONS_ATTRIBUTE: str = (
        "_ComposableNodeContainer__composable_node_descriptions"
    )
    _TARGET_CONTAINER_ATTRIBUTE: str = "_LoadComposableNodes__target_container"
    _TARGET_ACTION_ATTRIBUTE: str = "_OnActionEventBase__action_matcher"
    _ON_EXIT_ATTRIBUTE: str = "_ExecuteLocal__on_exit"

    def __init__(
        self,
        entity: LaunchDescriptionEntity,
        target_container: SomeSubstitutionsType | ComposableNodeContainer,
        *,
        condition: launch.Condition | None = None,
    ) -> None:
        """Create a RedirectComposition action.

        Args:
            entity: The entity to visit, e.g. an IncludeLaunchDescription.
            target_container: The container to load the composable nodes into, or its
                fully qualified name. A container has to be launched before this action.
            condition: The condition under which the entity is visited.
        """
        super().__init__(condition=condition)
        self._entity = entity
        self._shared_state = self._SharedState(target_container)

    @classmethod
    def from_launch_file(
        cls,
        package_name: str,
        launch_file: str,
        target_container: SomeSubstitutionsType | ComposableNodeContainer,
        *,
        launch_arguments: Iterable[tuple[SomeSubstitutionsType, SomeSubstitutionsType]]
        | None = None,
    ) -> RedirectComposition:
        """Create a RedirectComposition action that includes a launch file.

        The launch configurations of the parent are visible to the launch file, but
        changes made by the launch file do not affect the parent.

        Args:
            package_name: The package that contains the launch file.
            launch_file: The path of the launch file, relative to the 'launch'
                directory.
            target_container: The container to load the composable nodes into, or its
                fully qualified name. A container has to be launched before this action.
            launch_arguments: The launch arguments to pass to the launch file.
        """
        include = IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare(package_name), "launch", launch_file]
            ),
            launch_arguments=launch_arguments,
        )
        # An include has no scope of its own, so without the group, its arguments and
        # other launch configurations would also be set in the parent.
        return cls(GroupAction([include]), target_container)

    @override
    def get_sub_entities(self) -> list[LaunchDescriptionEntity]:
        return [self._entity]

    @override
    def execute(self, context: LaunchContext) -> list[LaunchDescriptionEntity]:
        if not isinstance(self._entity, self._TRAVERSED_TYPES):
            # Visiting e.g. a container would already launch it.
            return [self._redirect(self._entity)]

        return self._redirect_all(self._entity.visit(context))

    @staticmethod
    def _contains(entities: Iterable[object], entity: object) -> bool:
        return any(candidate is entity for candidate in entities)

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

        if isinstance(entity, self._TRAVERSED_TYPES):
            return self._create_nested(entity)

        if isinstance(entity, LoadComposableNodes):
            # The container can be in a preceding group, which launch only visits after
            # this function returns. Therefore, check the target when it is the turn of
            # this action.
            return OpaqueFunction(function=self._retarget, args=[entity])

        # These entities create other entities later, so redirect those at that time.
        # Keep the entities themselves, as others can refer to them, e.g. to cancel a
        # timer.
        if isinstance(entity, TimerAction):
            self._redirect_handle(entity)
        elif isinstance(entity, RegisterEventHandler):
            self._check_event_handler(entity)
            self._redirect_handle(entity.event_handler)
        elif isinstance(entity, ExecuteLocal):
            self._redirect_on_exit(entity)

        return entity

    def _redirect_all(
        self, entities: SomeEntitiesType | None
    ) -> list[LaunchDescriptionEntity]:
        if entities is None:
            return []
        if isinstance(entities, LaunchDescriptionEntity):
            entities = [entities]
        return [self._redirect(entity) for entity in entities]

    def _redirect_result(
        self, function: Callable[..., SomeEntitiesType | None]
    ) -> Callable[..., list[LaunchDescriptionEntity]]:
        return lambda *args: self._redirect_all(function(*args))

    def _redirect_handle(self, handler: TimerAction | BaseEventHandler) -> None:
        # Launch calls this method to get the entities to visit.
        handle = self._redirect_result(handler.handle)
        handler.handle = handle  # ty: ignore[invalid-assignment]

    def _redirect_on_exit(self, process: ExecuteLocal) -> None:
        # There is no default, so that a renamed attribute raises instead of launching
        # containers separately.
        on_exit = getattr(process, self._ON_EXIT_ATTRIBUTE)
        if on_exit is None:
            return

        function = on_exit if callable(on_exit) else lambda *_: on_exit
        setattr(process, self._ON_EXIT_ATTRIBUTE, self._redirect_result(function))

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

        # There is no default, so that a renamed attribute raises instead of dropping
        # nodes.
        node_descriptions = getattr(container, self._NODE_DESCRIPTIONS_ATTRIBUTE)
        return LoadComposableNodes(
            composable_node_descriptions=node_descriptions or [],
            target_container=self._shared_state.target_container,
            condition=container.condition,
        )

    def _retarget(
        self, context: LaunchContext, load_action: LoadComposableNodes
    ) -> list[LaunchDescriptionEntity]:
        # There is no default, so that a renamed attribute raises instead of keeping a
        # target that is not launched.
        target = getattr(load_action, self._TARGET_CONTAINER_ATTRIBUTE)
        if self._contains(self._shared_state.replaced_containers, target):
            setattr(
                load_action,
                self._TARGET_CONTAINER_ATTRIBUTE,
                self._shared_state.target_container,
            )
        return [load_action]

    def _check_event_handler(self, entity: RegisterEventHandler) -> None:
        # Not every event handler has this attribute, as not all target an action.
        target = getattr(entity.event_handler, self._TARGET_ACTION_ATTRIBUTE, None)
        if not isinstance(target, ComposableNodeContainer):
            return

        self._shared_state.event_handler_targets.append(target)
        if self._contains(self._shared_state.replaced_containers, target):
            self._warn_about_event_handler()
