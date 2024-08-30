# Copyright 2022 Addverb Technologies.
import matplotlib.pyplot as plt

ax = plt.gcf().gca()

def mapPlot(scene, verbose=False):
    """ Plot map using Matplotlib

    Args:
        scene (_type_): contains node graph
        verbose (bool, optional): If True, displays node names. Defaults to False.
    """
    pickCounter = 0
    dropCounter = 0

    # Iterate over every node in node list
    for node in scene.mGraph.mNodeObjectList:
        
        # Display pick, drop, node nodes
        if node.mType == 'pick':
            plt.plot(node.mX, node.mY, '+g')
            ax.add_artist(plt.Circle((node.mX, node.mY), 0.2, facecolor="None", edgecolor="green",
                                     linewidth=2.0, zorder=20))    
            if verbose:
                plt.text(node.mX, node.mY, "P" + node.mName, fontsize=10)
            pickCounter = pickCounter + 1
        else:
            if node.mType == 'drop':
                ax.add_artist(plt.Circle((node.mX, node.mY),0.2, facecolor="None", edgecolor="purple",
                                         linewidth=2.0, zorder=20))
                plt.plot(node.mX, node.mY, '+m')
                if verbose:
                    plt.text(node.mX, node.mY, "D" + node.mName, fontsize=10)
                dropCounter=dropCounter + 1
            else:
                plt.plot(node.mX, node.mY, '+b')
                if verbose:
                    plt.text(node.mX, node.mY, node.mName, fontsize=10)
    
    # Draw edges with arrow
    for edge in scene.mGraph.mEdgeObjectList:
        plt.arrow(edge.mFromNode.mX, edge.mFromNode.mY, (edge.mToNode.mX - edge.mFromNode.mX),
                  (edge.mToNode.mY - edge.mFromNode.mY), head_length=0.1, head_width=0.1, 
                  length_includes_head=True, ec='gray')
    
    # Display plot
    ax.set_aspect('equal', adjustable='box')
    plt.tight_layout()
    plt.show()
    
