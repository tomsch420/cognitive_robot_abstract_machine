"""
Tests of how :class:`NavigateKitchen` finds its way across the floor.
"""

from __future__ import annotations

import numpy as np

from experiments.robocasa_atomic_tasks.navigate import NavigateKitchen
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale

# %% spots in the free space of a floor whose surface lies above the world's root


def test_a_spot_in_the_free_space_of_a_raised_floor_surface_is_its_own_nearest_free_spot():
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        floor = Floor.create_with_new_body_in_world(
            name="floor", world=world, scale=Scale(x=4, y=4, z=0.01)
        )
    free_space = floor.planar_free_space(max_height=2.0)
    spot = np.array([0.5, 0.5])

    nearest = NavigateKitchen().nearest_free_spot(
        free_space=free_space, spot=spot, radius=0.1
    )

    np.testing.assert_array_equal(nearest, spot)
