// GoFa kinematic structure, transcribed directly from gofa.urdf
// (extracted/gofa_urdf/gofa/gofa.urdf). Each joint is revolute about its
// own local Z axis, after a fixed origin offset (xyz translation + rpy
// fixed-axis rotation) from its parent link frame - exactly the URDF
// convention, and the same convention used to derive the DH table in
// code/problem1/step2_derive_dh.m (so this model and the MATLAB FK
// should always agree).

export const JOINTS = [
  {
    name: 'joint1', parent: 'base_link', child: 'link1',
    xyz: [0, 0, 0.1865], rpy: [0, 0, 0],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint2', parent: 'link1', child: 'link2',
    xyz: [0, -0.086, 0.07652], rpy: [1.5708, 0, 0],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint3', parent: 'link2', child: 'link3',
    xyz: [0, 0.444, -0.001], rpy: [0, 0, 1.5708],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint4', parent: 'link3', child: 'link4',
    xyz: [0.10998, -0.09701, -0.08498], rpy: [1.5708, 0, 0],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint5', parent: 'link4', child: 'link5',
    xyz: [0, 0, 0.37302], rpy: [-1.5708, 0, 0],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint6', parent: 'link5', child: 'link6',
    xyz: [0.08, -0.06838, 0.0], rpy: [1.5708, 0, 0],
    type: 'revolute', limit: [-2.7453, 2.7925],
  },
  {
    name: 'joint7', parent: 'link6', child: 'end_effector',
    xyz: [0, -0.1527, 0.1261], rpy: [1.5708, -1.5708, 0],
    type: 'fixed',
  },
];

export const LINK_MESHES = {
  base_link: '/models/base_link.STL',
  link1: '/models/link1.STL',
  link2: '/models/link2.STL',
  link3: '/models/link3.STL',
  link4: '/models/link4.STL',
  link5: '/models/link5.STL',
  link6: '/models/link6.STL',
  end_effector: '/models/end_effector.STL',
};

export const JOINT_NAMES = JOINTS.filter(j => j.type === 'revolute').map(j => j.name);
