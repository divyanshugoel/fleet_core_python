# Copyright 2022 Addverb Technologies.
import matplotlib.pyplot as plt
import numpy as np
from sklearn import svm
from sklearn.datasets import make_blobs
from sklearn.inspection import DecisionBoundaryDisplay
from time import time

R = np.array([[0, 1], [1, 1], [1, 0], [1, -1], [0, -1], [-1, -1], [-1, 0], [-1, 1]])*2

X = np.array([[1, 1],
     [2, -3]])
y = np.array([0, 1])

# fit the model, don't regularize for illustration purposes
t1 = time()
for i in range(1):
    clf = svm.SVC(kernel="linear", C=1)
    clf.fit(X, y)
print(round((time() - t1)*1000, 2))
plt.scatter(X[:, 0], X[:, 1], c=y, s=30, cmap=plt.cm.Paired)

# get the separating hyperplane
w = clf.coef_[0]
m = -w[0] / w[1]
c = -(clf.intercept_[0]) / w[1]

val1 = w[0] * X[0][0] + w[1] * X[0][1] + clf.intercept_[0]
val2 = w[0] * X[1][0] + w[1] * X[1][1] + clf.intercept_[0]

if val1 < 0:
    print("robot 1 on negative side")
if val2 > 0:
    print("robot 2 on positive side")

normal1 = w
normal2 = -w

rp1 = np.argmax(normal1[0] * R[:, 0] + normal1[1] * R[:, 1])
rp2 = np.argmax(normal2[0] * R[:, 0] + normal2[1] * R[:, 1])

b1 = -(normal1[0] * (R[rp1][0] + X[0][0]) + normal1[1] * (R[rp1][1] + X[0][1]))
b2 = -(normal2[0] * (R[rp2][0] + X[1][0]) + normal2[1] * (R[rp2][1] + X[1][1]))

m1 = -normal1[0]/normal1[1]
m2 = -normal2[0]/normal2[1]

c1 = -b1/normal1[1]
c2 = -b2/normal2[1]

xx = np.linspace(-5, 5)
yy = m * xx + c
yy1 = m1 * xx + c1
yy2 = m2 * xx + c2


# plot the decision function
ax = plt.gca()

# plot hyperplane
ax.plot(xx, yy, label='normal')
ax.plot(xx, yy1, label='robot1')
ax.plot(xx, yy2, label='robot2')
# plot support vectors
ax.scatter(
    clf.support_vectors_[:, 0],
    clf.support_vectors_[:, 1],
    s=100,
    linewidth=1,
    facecolors="none",
    edgecolors="k",
)

# plot robot shape
robotOneShape = X[0] + R
robotTwoShape = X[1] + R
ax.scatter(robotOneShape[:, 0], robotOneShape[:, 1], color='red')
ax.scatter(robotTwoShape[:, 0], robotTwoShape[:, 1], color='blue')
plt.xlim(-8, 8)
plt.ylim(-8, 8)
plt.legend()
plt.grid()
plt.show()
