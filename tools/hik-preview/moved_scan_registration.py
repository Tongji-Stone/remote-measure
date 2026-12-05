"""Registration between scans after the object is repositioned."""
import numpy as np
import open3d as o3d


def register_moved(source, target):
    # Features permit a changed object orientation. Geometric checks reject weak overlaps.
    def features(cloud):
        down=cloud.voxel_down_sample(2.0)
        down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=6,max_nn=30))
        feat=o3d.pipelines.registration.compute_fpfh_feature(down,o3d.geometry.KDTreeSearchParamHybrid(radius=10,max_nn=60))
        return down,feat
    src,sf=features(source); dst,df=features(target)
    if min(len(src.points),len(dst.points)) < 50:
        raise ValueError('两轮共有点太少，无法可靠配准')
    reg=o3d.pipelines.registration
    guess=reg.registration_ransac_based_on_feature_matching(src,dst,sf,df,True,5.0,
        reg.TransformationEstimationPointToPoint(False),3,
        [reg.CorrespondenceCheckerBasedOnEdgeLength(.9),reg.CorrespondenceCheckerBasedOnDistance(5.0)],
        reg.RANSACConvergenceCriteria(50000,0.999))
    result=reg.registration_icp(src,dst,3.0,guess.transformation,reg.TransformationEstimationPointToPoint())
    reverse=reg.evaluate_registration(dst,src,3.0,np.linalg.inv(result.transformation))
    if result.fitness < .30 or reverse.fitness < .20 or result.inlier_rmse > 2.0:
        raise ValueError(f'物体配准重叠不足（匹配 {result.fitness:.0%}/{reverse.fitness:.0%}），请增加两轮共同可见区域')
    return result.transformation, float(result.fitness), float(result.inlier_rmse)
