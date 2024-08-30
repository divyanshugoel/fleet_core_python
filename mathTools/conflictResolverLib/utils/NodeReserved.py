# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
import copy
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtAlreadyReserved(self: 'mtConflictResolver', nodeName, agentIdx):
    return self.mShortestPathsNames[agentIdx].index(nodeName) + 1 <= self.mBPathHistoryLower[agentIdx][0]

def mtCanReserve(self: 'mtConflictResolver', nodeName, agentIdx):
    return self.mShortestPathsNames[agentIdx].index(nodeName) + 1 <= self.mBPathHistoryUpper[agentIdx][0]