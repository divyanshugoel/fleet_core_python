# Copyright 2022 Addverb Technologies.
import cvxpy as cp
import numpy as np
from time import time
from colorama import Fore

class mtConflictResolver:
    """Class ConflictResolution contains integer programming based algorithm 
    """
    def __init__(self, verbose, decayWeight, useMergeConstraints, useBidirectionalConstraints, useFootPrintConstraints, 
                 useReserveNextBeforeRotation, bufferMergeNode, footPrintLookAhead, useBlockBeforeGoal, goalReassigner, shortestPaths,
                 pathHistoryLower, pathHistoryUpper, agentIds, agentTypes, footPrintViolatedDict={}, agentOrientation=[]):
        self.mVerbose = verbose
        self.mDecayWeight = decayWeight
        self.mBufferMergeNode = bufferMergeNode
        self.mUseBlockBeforeGoal = useBlockBeforeGoal 
        self.mFootPrintLookAhead = footPrintLookAhead
        self.mUseMergeConstraints = useMergeConstraints
        self.mUseBidirectionalConstraints = useBidirectionalConstraints
        self.mUseFootprintConstraints = useFootPrintConstraints
        self.mUseGoalReassigner = goalReassigner
        self.mShortestPaths = shortestPaths
        self.mBPathHistoryLower = pathHistoryLower
        self.mBPathHistoryUpper = pathHistoryUpper
        self.mListOfAgentIds = agentIds
        self.mListOfAgentTypes = agentTypes
        self.mFootPrintViolatedLib = footPrintViolatedDict
        self.mOrientationsPath = agentOrientation
        self.mUseReserveNextBeforeRotation, self.mRNRLookAhead = useReserveNextBeforeRotation
        
        self.mNumAgents = 0
        self.mNumDecisionVariables = 0
        self.mNumAgentNodeDecisionVariables = 0
        self.mOptimizationTime = 0
        self.mSolutionFeasible = False
        self.mDeadlockAvoided = True

        self.mNumDecisionVariablesPerAgent = []
        self.mShortestPathsNames = []
        self.mNodeMotionPathsNames = []

        self.mLinCost = np.array([])

        self.mASequence = np.array([])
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
        self.mAFootPrintConstraints = np.array([])
        self.mBFootPrintConstraints = np.array([])
        
        self.mForceSequenceNodes = {}
        self.mUniquePathNodeDict = {}
        self.mNodeMotionDict = {}
        self.mAgentNodeIndexDict = {}
        self.mAgentStartDict = {}
        self.mAgentGoalDict = {}
        self.mDeadlockPairs = {}
        
    from .conflictResolverLib.objective.ObjectiveFunction import mtBuildObjectiveFunction
    from .conflictResolverLib.constraints.Sequence import mtBuildSequenceConstraints
    from .conflictResolverLib.constraints.PathHistory import mtBuildPathHistoryConstraints
    from .conflictResolverLib.constraints.FootprintConstraints import mtBuildFootPrintConstraints
    from .conflictResolverLib.constraints.BidirectionalConstraints import mtBuildBidirectionalConstraints
    from .conflictResolverLib.constraints.InitialConditions import mtBuildInitialBoundaryConstraints
    from .conflictResolverLib.constraints.CollisionAvoidance import mtBuildCollisionAvoidanceConstraints
    from .conflictResolverLib.utils.priority.GetScenarioNodes import mtGetCommonPath, mtGetOpposingPath, mtGetMergingNodes, mtFirstCollision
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
                                        
    
    