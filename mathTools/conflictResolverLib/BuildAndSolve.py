# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
import cvxpy as cp
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtBuildAndSolveProblem(self: 'mtConflictResolver'):
    """Build objective, constraints and solve problem

    Returns:
        list: Number of nodes to reserve of each agent
    """

    tStartBS = time()
    initSuccess = self.mtInitializeSolver()    
    
    # Sequence, path history, collision avoidance, initial boundary constraints    
    buildSeqSuccess = self.mtBuildSequenceConstraints()
    buildPathHisSuccess = self.mtBuildPathHistoryConstraints()
    buildCollAvoidSuccess = self.mtBuildCollisionAvoidanceConstraints()
    buildBoundarySuccess = self.mtBuildInitialBoundaryConstraints() 

    matricesA = []
    vectorsB = []

    matricesA.append((-1) * self.mASequence)
    matricesA.append((-1) * self.mAInitialBoundary)
    matricesA.append((-1) * self.mAPathHistory)
    matricesA.append(self.mAPathHistory)
    matricesA.append(self.mACollisionAvoidance)
    
    vectorsB.append((-1) * self.mBSequence)
    vectorsB.append((-1) * self.mBInitialBoundary)
    vectorsB.append((-1) * self.mBPathHistoryLower)
    vectorsB.append(self.mBPathHistoryUpper)
    vectorsB.append(self.mBCollisionAvoidance)

    # Critical zone constraints
    if self.mUseCriticalZoneConstraints:
        buildCriticalZoneSuccess = self.mtBuildCriticalZoneConstraints()
        if buildCriticalZoneSuccess:
            matricesA.append(self.mACriticalZoneConstraints)
            vectorsB.append(self.mBCriticalZoneConstraints)
    
    # Coupled-Zone constraints
    if self.mUseCoupledZoneConstraints:
        buildZoneReservationSuccess = self.mtBuildZoneReservationConstraints()
        buildZoneExclusionSuccess = self.mtBuildZoneExclusionConstraints()
        if buildZoneReservationSuccess and buildZoneExclusionSuccess:
            matricesA.append(self.mAZoneReservationConstraints)
            vectorsB.append(self.mBZoneReservationConstraints)
            matricesA.append(self.mAZoneExclusionConstraints)
            vectorsB.append(self.mBZoneExclusionConstraints)
    
    # Coupled-Path constraints
    if self.mUseCoupledPathConstraints:
        buildPathReservationExclusionSuccess = self.mtBuildPathReservationExclusionConstraints()
        if  buildPathReservationExclusionSuccess:
            matricesA.append(self.mAPathExclusionConstraints)
            vectorsB.append(self.mBPathExclusionConstraints)

    # Bidirectional constraints
    if self.mUseBidirectionalConstraints:
        buildBidirectionalSuccess = self.mtBuildBidirectionalConstraints()
        if buildBidirectionalSuccess:
            matricesA.append(self.mABidirectionalConstraints)
            vectorsB.append(self.mBBidirectionalConstraints)

    # Pseudo Bidirectional constraints
    if self.mUsePseudoBidirectionalConstraints:
        buildPseudoBidirectionalSuccess = self.mtBuildPseudoBidirectionalConstraints()
        if buildPseudoBidirectionalSuccess:
            matricesA.append(self.mAPseudoBidirectionalConstraints)
            vectorsB.append(self.mBPseudoBidirectionalConstraints)

    # Footprint constraints
    if self.mUseFootprintConstraints:
        buildFootprintSuccess = self.mtBuildFootPrintConstraints()
        if buildFootprintSuccess:
            matricesA.append(self.mAFootPrintConstraints)
            vectorsB.append(self.mBFootPrintConstraints)

    # Merge constraints
    if self.mUseMergeConstraints:
        buildMergeConstraints = self.mtBuildMergeConstraints()
        if buildMergeConstraints:
            matricesA.append(self.mAMergeConstraints)
            vectorsB.append(self.mBMergeConstraints)

    problemA = np.vstack(matricesA)
    problemB = np.vstack(vectorsB)

    self.mtDeadlockDetect()

    buildObjSuccess = self.mtBuildObjectiveFunction()
    c = self.mLinCost
    x = cp.Variable((self.mNumDecisionVariables, 1), boolean = True)

    tStart = time()
    try:
        prob = cp.Problem(cp.Maximize(c.T @ x), [problemA @ x <= problemB])
        prob.solve(solver='SCIPY')
    except cp.error.SolverError:
        self.mtPrint("Got SolverError", True)
    tEnd = time()

    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)

    if self.mVerbose == 3:
        self.mtPrint(f"Solve time: {round((tEnd-tStart) * 1000, 2)} ms")

    self.mOptimizationTime =  time()-tStartBS
    self.mSolutionFeasible = prob.status
    
    solutionIndices = []
    zoneSolutionDict = {}
    if self.mSolutionFeasible == "optimal":
        start, end = [0, 0]
        for i in range(len(self.mNumDecisionVariablesPerAgent)):
            end = int(self.mNumDecisionVariablesPerAgent[i])
            solutionIndices.append(np.sum(x.value[start:start+end]))
            start = start + end

        # for zoneName in self.mZoneDict:
        #     zoneData = self.mZoneDict[zoneName]
        #     zoneAgents = zoneData["agents"]
        #     zoneSolutionDict[zoneName] = []
        #     if len(zoneAgents) == 1:
        #         zoneSolutionDict[zoneName] = [str(self.mListOfAgentIds[zoneAgents[0]])]
        #     if len(zoneAgents) > 1:
        #         zoneIndices = zoneData["indices"]
        #         for agent, index in zip(zoneAgents, zoneIndices):
        #             if x.value[index] == 1:
        #                 zoneSolutionDict[zoneName].append(str(self.mListOfAgentIds[agent]))
    else:
        self.mtPrint("No solution found!", True)
       
        for i in range(self.mNumAgents):
            solutionIndices.append(int(1))
    
    return [solutionIndices, self.mDeadlocks, self.mNRDReasons, zoneSolutionDict, self.mConflictingPathsDict, self.mLogDataPrint]
