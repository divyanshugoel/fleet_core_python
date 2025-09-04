# Copyright 2022 Addverb Technologies.
import numpy as np
from copy import deepcopy
from time import time
from typing import Dict, Set
from colorama import Fore

class mtConflictResolver:
    """Class ConflictResolution contains integer programming based algorithm 
    """
    def __init__(self, params, shortestPaths, globalPaths,
                 pathHistoryLower, pathHistoryUpper, agentIds, agentTypes, 
                 footPrintViolatedDict, forcedFootPrintNodesSet, forcedZonesSet,
                 forcedPathsList, agentOrientation, useExtendedSafety, zoneDict,
                 agentPickedStatus, prevGlobalPathChanged, conflictingPathDict, agentGlobalPathOrientation, graph):
        self.mParams = params
        self.mGraph = graph

        self.mVerbose = self.mParams["verbose"]
        self.mDecayWeight = self.mParams["decayWeight"]
        self.mMergeNodeWeight = self.mParams["mergeNodeWeight"]
        self.mUseMergeConstraints = self.mParams["useMergeConstraints"]
        self.mUseBidirectionalConstraints = self.mParams["useBidirectionalConstraints"]
        self.mUsePseudoBidirectionalConstraints = self.mParams["usePseudoBidirectionalConstraints"]
        self.mUseFootprintConstraints = self.mParams["useFootPrintConstraints"]
        self.mUseReserveNextBeforeRotation, self.mRNRLookAhead = self.mParams["useReserveNextBeforeRotation"]
        self.mBufferMergeNode = self.mParams["bufferMergeNode"]
        self.mFootPrintLookAhead = self.mParams["footPrintLookAhead"]
        self.mUseBlockBeforeGoal = self.mParams["useBlockBeforeGoal"]
        self.mUseCriticalZoneConstraints = self.mParams["useCriticalZoneConstraints"]
        self.mUseCoupledZoneConstraints = self.mParams["useCoupledZoneConstraints"]
        self.mUseCoupledPathConstraints = self.mParams["useCoupledPathConstraints"]
        self.mUseGoalReassigner = False

        self.mShortestPaths = shortestPaths
        self.mGlobalPaths = globalPaths
        self.mBPathHistoryLower = pathHistoryLower
        self.mBPathHistoryUpper = pathHistoryUpper
        self.mListOfAgentIds = agentIds
        self.mListOfAgentTypes = agentTypes
        self.mFootPrintViolatedLib = footPrintViolatedDict
        self.mOrientationsPath = agentOrientation
        self.mUseExtendedSafety = useExtendedSafety
        self.mZoneDict = deepcopy(zoneDict)
        self.mAgentPickedStatus = agentPickedStatus
        self.mForcedFootPrintNodesSet = forcedFootPrintNodesSet
        self.mForcedZonesSet = forcedZonesSet
        self.mForcedPathsList = forcedPathsList
        self.mPrevGlobalPathChanged = prevGlobalPathChanged
        self.mConflictingPathsDict = deepcopy(conflictingPathDict)
        self.mGlobalPathOrientations = agentGlobalPathOrientation

        self.mNumAgents = 0
        self.mNumDecisionVariables = 0
        self.mNumAgentNodeDecisionVariables = 0
        self.mNumAgentZoneDecisionVariables = 0
        self.mOptimizationTime = 0
        self.mSolutionFeasible = False
        self.mDeadlockAvoided = True

        self.mNumDecisionVariablesPerAgent = []
        self.mShortestPathsNames = []
        self.mGlobalPathNames = []
        self.mNodeMotionPathsNames = []
        self.mGlobalNodeMotionPathsNames = []
        self.mNodeInZones : Dict[str : Set] = {}

        self.mLinCost = np.array([])

        self.mASequence = np.array([])
        self.mBSequence = np.array([])
        self.mACriticalZoneConstraints = np.array([])
        self.mBCriticalZoneConstraints = np.array([])
        self.mAZoneReservationConstraints = np.array([])
        self.mBZoneReservationConstraints = np.array([])
        self.mAZoneExclusionConstraints = np.array([])
        self.mBZoneExclusionConstraints = np.array([])
        self.mAPathExclusionConstraints = np.array([])
        self.mBPathExclusionConstraints = np.array([])
        self.mBSequence = np.array([])
        self.mAMergeConstraints = np.array([])
        self.mBMergeConstraints = np.array([])
        self.mAPathHistory = np.array([])
        self.mACyclicAvoidance = np.array([])
        self.mBCyclicAvoidance = np.array([])
        self.mACollisionAvoidance = np.array([])
        self.mBCollisionAvoidance = np.array([])
        self.mAInitialBoundary = np.array([])
        self.mBInitialBoundary = np.array([])
        self.mABidirectionalConstraints = np.array([])
        self.mBBidirectionalConstraints = np.array([])
        self.mAPseudoBidirectionalConstraints = np.array([])
        self.mBPseudoBidirectionalConstraints = np.array([])
        self.mAFootPrintConstraints = np.array([])
        self.mBFootPrintConstraints = np.array([])
        
        self.mPathNodeGraph = {}
        self.mForceSequenceNodes = {}
        self.mUniquePathNodeDict = {}
        self.mNodeMotionDict = {}
        self.mAgentNodeIndexDict = {}
        self.mAgentPathIndexDict = {}
        self.mAgentZoneIndexDict = {}
        self.mAgentZoneNodesDict = {}
        self.mAgentStartDict = {}
        self.mAgentGoalDict = {}
        self.mDeadlockPairs = {}
        self.mNRDReasons = []
        self.mDeadlocks = []

        self.mLogDataPrint = []

        self.mTotalComputationalTime = 0
        
    from .conflictResolverLib.objective.ObjectiveFunction import mtBuildObjectiveFunction
    from .conflictResolverLib.constraints.Sequence import mtBuildSequenceConstraints
    from .conflictResolverLib.constraints.PathHistory import mtBuildPathHistoryConstraints
    from .conflictResolverLib.constraints.FootprintConstraints import mtBuildFootPrintConstraints
    from .conflictResolverLib.constraints.BidirectionalConstraints import mtBuildBidirectionalConstraints
    from .conflictResolverLib.constraints.PseudoBidirectionalConstraints import mtBuildPseudoBidirectionalConstraints
    from .conflictResolverLib.constraints.InitialConditions import mtBuildInitialBoundaryConstraints
    from .conflictResolverLib.constraints.CollisionAvoidance import mtBuildCollisionAvoidanceConstraints
    from .conflictResolverLib.constraints.CriticalZoneConstraints import mtBuildCriticalZoneConstraints
    from .conflictResolverLib.constraints.ZoneReservationConstraints import mtBuildZoneReservationConstraints
    from .conflictResolverLib.constraints.ZoneExclusionConstraints import mtBuildZoneExclusionConstraints
    from .conflictResolverLib.constraints.PathReservationExclusionConstraints import mtIsSubPath, mtBuildPathReservationExclusionConstraints
    from .conflictResolverLib.deadlockDetector.DeadlockDetector import mtDeadlockDetect
    from .conflictResolverLib.utils.priority.GetScenarioNodes import mtGetCommonPath, mtGetOpposingPath, mtIsColliding, mtComputeAgentFlow, \
                                                                    mtGetMergingNodes, mtFirstCollision, mtGetOrderedPaths
    from .conflictResolverLib.BuildAndSolve import mtBuildAndSolveProblem
    from .conflictResolverLib.InitializeVariables import mtInitializeSolver
    from .conflictResolverLib.constraints.CyclicDeadlockAvoidance import mtBuildCyclicDeadlockAvoidanceConstraints
    from .conflictResolverLib.utils.NodeReserved import mtAlreadyReserved, mtCanReserve
    from .conflictResolverLib.constraints.MergeConstraints import mtBuildMergeConstraints
    
    def mtPrint(self, text, critical = False):
        if not critical:
            print(Fore.LIGHTBLUE_EX + str(time()) + "\t" + "[Conflict Resolver]: " + text)
        else:
            print(Fore.RED + str(time()) + "\t" + "[Conflict Resolver]: " + text)