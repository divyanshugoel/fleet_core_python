# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffAssignPickNode(self: 'ffFleet', agentId):
    """Return a node from pickup station

    Returns:
        mtNode: pick node
    """
    return self.mTaskScheduler.mtPickAllocatorFixed(agentId)

def ffAssignDropNode(self: 'ffFleet', agentId):
    """Return a node from drop station

    Returns:
        mtNode: drop node
    """
    return self.mTaskScheduler.mtDropAllocatorFixed(agentId)

def ffAssignHospitalNode(self: 'ffFleet', agentId):
    """Return a node from hospital station

    Returns:
        mtNode: hospital node
    """
    return self.mTaskScheduler.mtHospitalAllocatorFixed(agentId)
