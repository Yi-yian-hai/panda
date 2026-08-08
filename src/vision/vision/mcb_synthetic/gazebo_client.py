"""Gazebo dataset-entity safety policy and lazy ROS service client helpers."""


DATASET_TARGET_ENTITY = 'dg_mcb_dataset_target'
DATASET_OCCLUDER_PREFIX = 'dg_mcb_dataset_occluder_'
PROTECTED_ENTITY_NAMES = frozenset((
    'outfeed_photoeye', 'dg_mcb_outfeed_test', 'robot1_cell', 'robot2_cell', 'robot3_cell',
))


def is_dataset_entity_name(name):
    name = str(name)
    return name == DATASET_TARGET_ENTITY or name.startswith(DATASET_OCCLUDER_PREFIX)


def require_dataset_entity_name(name):
    name = str(name)
    if name in PROTECTED_ENTITY_NAMES or not is_dataset_entity_name(name):
        raise ValueError('refusing non-dataset Gazebo entity: {0}'.format(name))
    return name


def cleanup_candidates(entity_names):
    return tuple(name for name in entity_names if is_dataset_entity_name(name))


class GazeboDatasetClient:
    """Dataset-only wrapper around Gazebo Classic services.

    The caller supplies ROS service clients so this safety layer remains unit
    testable without ROS. Every destructive target passes the local whitelist.
    """

    def __init__(self, spawn_client=None, set_state_client=None, get_state_client=None, delete_client=None):
        self.spawn_client = spawn_client
        self.set_state_client = set_state_client
        self.get_state_client = get_state_client
        self.delete_client = delete_client
        self._owned = set()

    def remember_spawned(self, entity_name):
        self._owned.add(require_dataset_entity_name(entity_name))

    @property
    def owned_entities(self):
        return tuple(sorted(self._owned))

    def forget_deleted(self, entity_name):
        self._owned.discard(require_dataset_entity_name(entity_name))

    def cleanup_names(self):
        """Return the exact safe deletion set for the ROS orchestration layer."""

        return tuple(sorted(require_dataset_entity_name(name) for name in self._owned))
