def mtGetMergingNodes(self: 'mtConflictResolver', pathOne, pathTwo, motionOne, motionTwo):
    """Perform intersection of two shortest path and obtain footprint violate segments

    Args:
        pathOne (list): shortest path (names only) of agent one
        pathTwo (list): shortest path (names only) of agent two

    Returns:
        set: node names
    """ 
    firstCollisionAgentOne = []
    firstCollisionAgentTwo = []

    for i in range(len(motionOne)):
        for j in range(len(motionTwo)):
            if motionOne[i] + motionTwo[j] in self.mFootPrintViolatedLib \
                or motionTwo[j] + motionOne[i] in self.mFootPrintViolatedLib:

                if len(firstCollisionAgentOne) == 0:
                    firstCollisionAgentOne = [i, j]
                elif firstCollisionAgentOne[0] > i:
                    firstCollisionAgentOne = [i, j]
                elif firstCollisionAgentOne[0] == i:
                    if firstCollisionAgentOne[1] > j:
                        firstCollisionAgentOne = [i, j]

                if len(firstCollisionAgentTwo) == 0:
                    firstCollisionAgentTwo = [i, j]
                elif firstCollisionAgentTwo[1] > j:
                    firstCollisionAgentTwo = [i, j]
                elif firstCollisionAgentTwo[1] == j:
                    if firstCollisionAgentTwo[0] > i:
                        firstCollisionAgentTwo = [i, j]
    
    pairOne = []
    pairTwo = []

    if len(firstCollisionAgentOne) == 2:
        if (firstCollisionAgentOne[0] <= firstCollisionAgentTwo[0] and firstCollisionAgentOne[1] >= firstCollisionAgentTwo[1]):
            pairOne.append(motionOne[firstCollisionAgentOne[0]][0])
            pairTwo.append(motionTwo[firstCollisionAgentOne[1]][0])
    
    if len(firstCollisionAgentTwo) == 2:
        if (firstCollisionAgentOne[0] >= firstCollisionAgentTwo[0] and firstCollisionAgentOne[1] <= firstCollisionAgentTwo[1]):
            pairOne.append(motionOne[firstCollisionAgentTwo[0]][0])
            pairTwo.append(motionTwo[firstCollisionAgentTwo[1]][0])
    
    if len(pairOne) == 0 and len(pairTwo) == 0:
        return [], [], -100
    
    return pairOne, pairTwo, -1 