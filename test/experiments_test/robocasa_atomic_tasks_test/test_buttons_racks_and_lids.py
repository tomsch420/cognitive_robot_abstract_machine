"""
Tests of the PandaOmron pressing buttons, pushing switches down, pulling racks out and
moving what stands under a ceiling in RoboCasa's kitchen in MuJoCo.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.blender import (
    CloseBlenderLid,
    OpenBlenderLid,
    TurnOnBlender,
)
from experiments.robocasa_atomic_tasks.coffee import StartCoffeeMachine
from experiments.robocasa_atomic_tasks.electric_kettle import (
    CloseElectricKettleLid,
    OpenElectricKettleLid,
    TurnOnElectricKettle,
)
from experiments.robocasa_atomic_tasks.microwave import (
    TurnOffMicrowave,
    TurnOnMicrowave,
)
from experiments.robocasa_atomic_tasks.pick_place import (
    PickPlaceCabinetToCounter,
    PickPlaceCounterToMicrowave,
    PickPlaceFridgeShelfToDrawer,
)
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.tasks import RoboCasaAtomicTask
from experiments.robocasa_atomic_tasks.toaster import TurnOnToaster
from experiments.robocasa_atomic_tasks.toaster_oven import SlideToasterOvenRack

# %% tasks accomplished in physics


@pytest.mark.parametrize(
    "task_type",
    [
        TurnOnMicrowave,
        TurnOffMicrowave,
        StartCoffeeMachine,
        TurnOnBlender,
        TurnOnToaster,
        TurnOnElectricKettle,
        OpenElectricKettleLid,
        CloseElectricKettleLid,
        SlideToasterOvenRack,
        OpenBlenderLid,
        CloseBlenderLid,
        PickPlaceCabinetToCounter,
        PickPlaceCounterToMicrowave,
        PickPlaceFridgeShelfToDrawer,
    ],
)
def test_the_panda_omron_accomplishes_the_task(task_type: type[RoboCasaAtomicTask]):
    task = task_type(robot=RobotModel.PANDA_OMRON, physics=True, seed=0)

    assert task.run()
