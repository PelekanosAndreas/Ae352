
import numpy as np

def rotation_matrix(phi, theta, psi):
    """
    Converts vectors from the drone's body frame
    to the inertial frame.

    phi   = roll  (radians)
    theta = pitch (radians)
    psi   = yaw   (radians)
    """

    # Roll 
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(phi), -np.sin(phi)],
        [0, np.sin(phi),  np.cos(phi)]
    ])

    # Pitch 
    Ry = np.array([
        [ np.cos(theta), 0, np.sin(theta)],
        [0, 1, 0],
        [-np.sin(theta), 0, np.cos(theta)]
    ])

    # Yaw
    Rz = np.array([
        [np.cos(psi), -np.sin(psi), 0],
        [np.sin(psi),  np.cos(psi), 0],
        [0, 0, 1]
    ])

    return Rz @ Ry @ Rx


if __name__ == "__main__":
    print("Rotation matrix:")
    print(rotation_matrix(0, 0, 0))
