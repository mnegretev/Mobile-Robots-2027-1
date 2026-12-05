#
# MOBILE ROBOTS - FI-UNAM, 2027-1
# INVERSE KINEMATICS BY NEWTON-RAPHSON
#
# Instructions:
# Write the code necessary to solve the inverse kinematics problem
# using the Newton-Raphson method.
# MODIFY ONLY THE SECTIONS MARKED WITH THE 'TODO' COMMENT
#

import rclpy
from rclpy.node import Node
from manip_msgs.srv import *
import numpy
import math

NAME = "Baños Reyes Renata"

H0 = [[1.0, 0.0, 0.0, 0.000],
      [0.0, 1.0, 0.0, 0.000],
      [0.0, 0.0, 1.0, 0.267],
      [0.0, 0.0, 0.0, 1.000]]

H1 = [[1.0,  0.0, 0.0, 0.0],
      [0.0,  0.0, 1.0, 0.0],
      [0.0, -1.0, 0.0, 0.0],
      [0.0,  0.0, 0.0, 1.0]]

H2 = [[1.0, 0.0, 0.0,  0.0535],
      [0.0, 1.0, 0.0, -0.2845],
      [0.0, 0.0, 1.0,  0.000],
      [0.0, 0.0, 0.0,  1.000]]

H3 = [[1.0,  0.0, 0.0, 0.0775],
      [0.0,  0.0, 1.0, 0.3425],
      [0.0, -1.0, 0.0, 0.000],
      [0.0,  0.0, 0.0, 1.000]]

H4 = [[1.0, 0.0,  0.0, 0.000],
      [0.0, 0.0, -1.0, 0.000],
      [0.0, 1.0,  0.0, 0.000],
      [0.0, 0.0,  0.0, 1.000]]

H5 = [[1.0,  0.0, 0.0, 0.076],
      [0.0,  0.0, 1.0, 0.097],
      [0.0, -1.0, 0.0, 0.000],
      [0.0,  0.0, 0.0, 1.000]]

H6 = [[1.0, 0.0, 0.0, 0.000],
      [0.0, 1.0, 0.0, 0.000],
      [0.0, 0.0, 1.0, 0.172],
      [0.0, 0.0, 0.0, 1.000]]

Hs = [numpy.asarray(H0), numpy.asarray(H1), numpy.asarray(H2),
      numpy.asarray(H3), numpy.asarray(H4), numpy.asarray(H5),
      numpy.asarray(H6)]


class IKNewtonRaphsonNode(Node):

    def matrix_to_euler_xyz(self, R):

        sy = numpy.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])

        singular = sy < 1e-6

        if not singular:
            x = numpy.arctan2(R[2, 1], R[2, 2])
            y = numpy.arctan2(-R[2, 0], sy)
            z = numpy.arctan2(R[1, 0], R[0, 0])
        else:
            x = numpy.arctan2(-R[1, 2], R[1, 1])
            y = numpy.arctan2(-R[2, 0], sy)
            z = 0

        return x, y, z

    def forward_kinematics(self, Q):

        H = numpy.identity(4)
        R, P, Y = 0, 0, 0

        #
        # TODO:
        # Calculate the forward kinematics given the set of six angles 'q'
        #

        H = numpy.identity(4)

        for i, q in enumerate(Q):

            c = math.cos(q)
            s = math.sin(q)

            Rz = numpy.asarray([
                [c, -s, 0.0, 0.0],
                [s, c, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0]
            ])

            H = H @ Hs[i] @ Rz

        H = H @ Hs[6]

        R, P, Y = self.matrix_to_euler_xyz(H[0:3, 0:3])

        return numpy.asarray([
            H[0, 3],
            H[1, 3],
            H[2, 3],
            R,
            P,
            Y
        ])

    def jacobian(self, Q):

        delta_q = 0.000001

        J = numpy.asarray([[0.0 for q in Q] for i in range(6)])

        #
        # TODO:
        # Calculate the Jacobian using numerical central differences
        #

        Q = numpy.asarray(Q, dtype=float)

        n = len(Q)

        J = numpy.zeros((6, n))

        q_next = numpy.tile(Q, (n, 1)) + delta_q * numpy.identity(n)

        q_prev = numpy.tile(Q, (n, 1)) - delta_q * numpy.identity(n)

        for i in range(n):

            X_next = self.forward_kinematics(q_next[i])
            X_prev = self.forward_kinematics(q_prev[i])

            diff = X_next - X_prev

            diff[3:] = numpy.arctan2(
                numpy.sin(diff[3:]),
                numpy.cos(diff[3:])
            )

            J[:, i] = diff / (2.0 * delta_q)

        return J

    def inverse_kinematics(self, Xd, init_guess=numpy.zeros(6), max_iter=2000):

        Xd = numpy.asarray(Xd, dtype=float)

        Q = numpy.asarray(init_guess, dtype=float).copy()[:6]

        iterations = 0
        success = False

        #
        # TODO:
        # Solve the IK problem using Newton-Raphson
        #

        TOL = 1e-6

        wrap = lambda a: numpy.arctan2(numpy.sin(a), numpy.cos(a))

        X = self.forward_kinematics(Q)

        error = X - Xd
        error[3:] = wrap(error[3:])

        while numpy.linalg.norm(error) > TOL and iterations < max_iter:

            J = self.jacobian(Q)

            Q = Q - numpy.linalg.pinv(J) @ error

            Q = wrap(Q)

            X = self.forward_kinematics(Q)

            error = X - Xd
            error[3:] = wrap(error[3:])

            iterations += 1

        success = numpy.linalg.norm(error) <= TOL

        if success:
            self.get_logger().info(
                "IK solved after " + str(iterations) + " steps. Q=" + str(Q)
            )
        else:
            self.get_logger().info("Cannot solve IK")

        return success, Q

    def callback_ik_pose2pose(self, req, resp):

        N = self.get_parameter('N').get_parameter_value().integer_value

        Xd = [req.x, req.y, req.z, req.roll, req.pitch, req.yaw]

        self.get_logger().info(
            "Calculating IK for " + str(Xd) +
            " with max " + str(N) +
            " iterations and Qo=" + str(req.initial_guess)
        )

        success, Q = self.inverse_kinematics(Xd, req.initial_guess, N)

        resp.q = Q.tolist() if success else []

        return resp

    def callback_forward_kinematics(self, req, resp):

        X = self.forward_kinematics(req.q)

        resp.x, resp.y, resp.z = X[0], X[1], X[2]
        resp.roll, resp.pitch, resp.yaw = X[3], X[4], X[5]

        return resp

    def __init__(self):

        super().__init__("inverse_kinematics")

        self.get_logger().info(
            "INITIALIZING INVERSE KINEMATICS BY NEWTON-RAPHSON NODE - " + NAME
        )

        self.declare_parameter('N', 100)

        self.srv_ik = self.create_service(
            InverseKinematicsPose2Pose,
            '/manipulation/ik_pose2pose',
            self.callback_ik_pose2pose
        )

        self.srv_fk = self.create_service(
            ForwardKinematics,
            '/manipulation/forward_kinematics',
            self.callback_forward_kinematics
        )


def main(args=None):

    rclpy.init(args=args)

    ik_node = IKNewtonRaphsonNode()

    rclpy.spin(ik_node)

    ik_node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()