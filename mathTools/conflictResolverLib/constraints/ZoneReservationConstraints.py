# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtBuildZoneReservationConstraints(self: 'mtConflictResolver'):
    """Build zone reservation constraints
    
    Returns:
        bool: True or False
    """

    tStart = time()
    AZoneReservationConstraints = []
    for zoneName, zoneData in self.mZoneDict.items():
        # For every zone
        for i, id in enumerate(self.mListOfAgentIds):
            # For every agent
            # Check whether this agent passes thorugh the zone
            if (i, zoneName) not in self.mAgentZoneNodesDict:
                # agent does not pass through this zone
                continue
            
            commonNodes = self.mAgentZoneNodesDict[i, zoneName]
            for node in commonNodes:
                # Write the constraint: Delta_agent_zone >= Delta_agent_node
                constr = self.mNumDecisionVariables * [0]
                constr[self.mAgentNodeIndexDict[i, node]] = 1
                constr[self.mAgentZoneIndexDict[i, zoneName]] = -1
                AZoneReservationConstraints.append(constr)
            
            # Write the constraint: Delta_agent_zone <= Sum(Delta_agent_node)
            constr = self.mNumDecisionVariables * [0]
            constr[self.mAgentZoneIndexDict[i, zoneName]] = 1
            for node in commonNodes:
                constr[self.mAgentNodeIndexDict[i, node]] = -1
            AZoneReservationConstraints.append(constr)
    
    bZoneReservationConstraints = len(AZoneReservationConstraints) * [0]

    self.mAZoneReservationConstraints = np.array(AZoneReservationConstraints)
    self.mBZoneReservationConstraints = np.array(bZoneReservationConstraints).reshape(-1, 1)
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Zone Reservation constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAZoneReservationConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(AZoneReservationConstraints)   
