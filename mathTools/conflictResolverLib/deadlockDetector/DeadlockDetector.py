# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
from colorama import Fore
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtDeadlockDetect(self: 'mtConflictResolver'):
    """Detect deadlocks, if any, between the agents.
    Print the reasons for the deadlock.
    """

    tStart = time()
    NRD = {}
    # Given the list of collision-avoidance, coupled-path, and footprint constraints
    # Print the reasons for a deadlock.
    for  i in range(self.mNumAgents):
        path1 = self.mShortestPathsNames[i]
        N1 = len(path1)
        m1 = int(self.mBPathHistoryLower[i][0])
        if m1 >= N1:
            continue
        for j in range(self.mNumAgents):
            if i == j:
                continue
            path2 = self.mShortestPathsNames[j]
            N2 = len(path2)
            m2 = int(self.mBPathHistoryLower[j][0])
            # Agent j will definitely reserve it's first m2 nodes
            cannotMove = False
            for k in range(m2):
                for constraint in self.mACollisionAvoidance:
                    if constraint[self.mAgentNodeIndexDict[i, path1[m1]]] and constraint[self.mAgentNodeIndexDict[j, path2[k]]]:
                        reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: Collision Avoidance"
                        self.mNRDReasons.append(reason)
                        NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                        cannotMove = True
                        break
                if cannotMove:
                    break

                for constraint in self.mAPathExclusionConstraints:
                    if constraint[self.mAgentNodeIndexDict[i, path1[m1]]] and constraint[self.mAgentNodeIndexDict[j, path2[k]]]:
                        reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: Path Exclusion"
                        self.mNRDReasons.append(reason)
                        NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                        cannotMove = True
                        break
                if cannotMove:
                    break

                for constraint in self.mAPseudoBidirectionalConstraints:
                    if constraint[self.mAgentNodeIndexDict[i, path1[m1]]] and constraint[self.mAgentNodeIndexDict[j, path2[k]]]:
                        reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: Pseudo Bidirectional"
                        self.mNRDReasons.append(reason)
                        NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                        cannotMove = True
                        break
                if cannotMove:
                    break

                for constraint in self.mAFootPrintConstraints:
                    if constraint[self.mAgentNodeIndexDict[i, path1[m1]]] and constraint[self.mAgentNodeIndexDict[j, path2[k]]]:
                        reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: FootPrint"
                        self.mNRDReasons.append(reason)
                        NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                        cannotMove = True
                        break
                
                if cannotMove:
                    break

                for constraint in self.mABidirectionalConstraints:
                    if constraint[self.mAgentNodeIndexDict[i, path1[m1]]] and constraint[self.mAgentNodeIndexDict[j, path2[k]]]:
                        reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: Bi-directional paths"
                        self.mNRDReasons.append(reason)
                        NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                        cannotMove = True
                        break
                
                if cannotMove:
                    break

                zones1 = self.mNodeInZones.setdefault(path1[m1], set())
                zones2 = self.mNodeInZones.setdefault(path2[k], set())
                
                if len(zones1) == 0 or len(zones2) == 0:
                    continue

                for commonZone in zones1.intersection(zones2):
                    for constraint in self.mAZoneExclusionConstraints:
                        if constraint[self.mAgentZoneIndexDict[i, commonZone]] and constraint[self.mAgentZoneIndexDict[j, commonZone]]:
                            reason = f"Agent {self.mListOfAgentIds[i]} cannot reserve {path1[m1]} because of Agent {self.mListOfAgentIds[j]} at {path2[k]}; Reason: Zone-Exclusion"
                            self.mNRDReasons.append(reason)
                            NRD.setdefault(self.mListOfAgentIds[i], []).append(self.mListOfAgentIds[j])
                            cannotMove = True
                            break
                    
                    if cannotMove:
                        break
                
                if cannotMove:
                    break


    def tarjans_scc(graph):
        """
        Finds all strongly connected components (SCCs) in a directed graph using Tarjan's algorithm.
        
        :param graph: A dictionary representing the graph, where keys are nodes and values are lists of neighbors.
        :return: A list of SCCs, each represented as a list of nodes.
        """
        index = 0  # Unique index assigned to each node during DFS
        stack = []  # Stack to keep track of the DFS path
        indices = {}  # To store the discovery index of each node
        low_links = {}  # To store the smallest reachable index for each node
        on_stack = set()  # To check if a node is currently on the stack
        sccs = []  # List to store the strongly connected components

        def strong_connect(node):
            nonlocal index
            indices[node] = low_links[node] = index
            index += 1
            stack.append(node)
            on_stack.add(node)

            # Visit all neighbors
            for neighbor in graph.get(node, []):
                if neighbor not in indices:  # If the neighbor hasn't been visited
                    strong_connect(neighbor)
                    low_links[node] = min(low_links[node], low_links[neighbor])
                elif neighbor in on_stack:  # If the neighbor is in the stack, it's part of the current SCC
                    low_links[node] = min(low_links[node], indices[neighbor])

            # If node is the root of an SCC
            if low_links[node] == indices[node]:
                scc = []
                while True:
                    w = stack.pop()
                    on_stack.remove(w)
                    scc.append(w)
                    if w == node:
                        break
                sccs.append(scc)

        # Call strong_connect for each node in the graph
        for vertex in graph:
            if vertex not in indices:
                strong_connect(vertex)

        return sccs
    

    deadlocks = tarjans_scc(NRD)

    for deadlock in deadlocks:
        if len(deadlock) == 1:
            continue
        self.mDeadlocks.append(deadlock)


    tEnd = time()

    if self.mVerbose == 3:
        self.mtPrint(f"Deadlock Detect time: {round((tEnd - tStart) * 1000, 2)} ms")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)

    return
