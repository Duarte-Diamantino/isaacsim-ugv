"""Bounded recent observed voxels; retain measured coordinates, never fill gaps."""
import numpy as np


def voxel_indices(points,size=.025):
    cells=np.floor(points/size).astype(np.int64)
    if np.any(np.abs(cells)>=2**20):
        raise ValueError('Point outside supported sensor range')
    cells+=2**20
    keys=(cells[:,0]<<42)|(cells[:,1]<<21)|cells[:,2]
    return np.unique(keys,return_index=True)[1]


class PointMemory:
    def __init__(self):
        self.clear()

    def clear(self):
        self.points=np.empty((0,3))
        self.times=np.empty(0)

    def update(self,points,now):
        points=points[voxel_indices(points)]
        keep=now-self.times<4.
        # New samples precede old samples, so unique keeps the latest observation.
        merged=np.concatenate([points,self.points[keep]])
        times=np.concatenate([np.full(len(points),now),self.times[keep]])
        indices=voxel_indices(merged)
        self.points=merged[indices];self.times=times[indices]
        return self.points
