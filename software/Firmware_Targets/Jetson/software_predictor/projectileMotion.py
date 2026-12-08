import numpy

GRAVITY = 9.81

TENNIS_BALL_SPEED = 11.176       # 25 mph in m/s

# Measured / estimated system timing
PROCESSING_LATENCY = 0.039       # vision + computation delay
LAUNCH_DELAY = 0.050             # difference between launch command and actual send

# Gimbal motion characteristics from config.h
YAW_ACCELERATION = 10.0          # rad/s^2
YAW_DECELERATION = 10.0          # rad/s^2
YAW_VELOCITY_LIMIT = 40.0        # rad/s

PITCH_ACCELERATION = 10.0        # rad/s^2
PITCH_DECELERATION = 10.0        # rad/s^2
PITCH_VELOCITY_LIMIT = 40.0      # rad/s


LAUNCHER_POSITION = numpy.array([
    0.0,
    0.0,
    0.0
], dtype=numpy.float64)


def shortestAngleDifference(target, current):
    """
    Return the smallest angular difference between two angles.

    Both arguments are radians.
    """
    return (
        (target - current + numpy.pi)
        % (2.0 * numpy.pi)
        - numpy.pi
    )


def estimateAxisMoveTime(
    distance,
    acceleration,
    deceleration,
    velocityLimit
):
   #silly AI math to find how long the axis will take to move from position a to b

    distance = abs(distance)

    if distance <= 0.0:
        return 0.0

    if (
        acceleration <= 0.0
        or deceleration <= 0.0
        or velocityLimit <= 0.0
    ):
        return 0.0

    accelDistance = (
        velocityLimit**2
        / (2.0 * acceleration)
    )

    decelDistance = (
        velocityLimit**2
        / (2.0 * deceleration)
    )

    distanceToReachVelocityLimit = (
        accelDistance
        + decelDistance
    )

#short move, the turret tends to shake on short
    if distance < distanceToReachVelocityLimit:

        peakVelocity = numpy.sqrt(
            (
                2.0
                * distance
                * acceleration
                * deceleration
            )
            / (
                acceleration
                + deceleration
            )
        )

        accelerationTime = (
            peakVelocity
            / acceleration
        )

        decelerationTime = (
            peakVelocity
            / deceleration
        )

        return (
            accelerationTime
            + decelerationTime
        )
#the mootor moves faster based on how much movement; longer means more acceleration
    accelerationTime = (
        velocityLimit
        / acceleration
    )

    decelerationTime = (
        velocityLimit
        / deceleration
    )

    cruiseDistance = (
        distance
        - distanceToReachVelocityLimit
    )

    cruiseTime = (
        cruiseDistance
        / velocityLimit
    )

    return (
        accelerationTime
        + cruiseTime
        + decelerationTime
    )


def estimateGimbalTime( #estimates total gimbal movement time from angles pulled
    currentYaw,
    currentPitch,
    targetYaw,
    targetPitch
):


    yawDistance = abs(
        shortestAngleDifference(
            targetYaw,
            currentYaw
        )
    )

    pitchDistance = abs(
        targetPitch
        - currentPitch
    )

    yawTime = estimateAxisMoveTime(
        yawDistance,
        YAW_ACCELERATION,
        YAW_DECELERATION,
        YAW_VELOCITY_LIMIT
    )

    pitchTime = estimateAxisMoveTime(
        pitchDistance,
        PITCH_ACCELERATION,
        PITCH_DECELERATION,
        PITCH_VELOCITY_LIMIT
    )

    return max(
        yawTime,
        pitchTime
    )


class BallKalman:

    def __init__(self):
        self.state = numpy.zeros(
            6,
            dtype=numpy.float64
        )

        self.measurementCount = 0
        self.finalIntercept = None
        self.minMeasurementsForIntercept = 3

        self.initialP = numpy.diag([
            0.05**2,
            0.05**2,
            0.10**2,
            5.0**2,
            5.0**2,
            5.0**2
        ])

        self.P = self.initialP.copy()

        self.H = numpy.array([
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0]
        ], dtype=numpy.float64)

        self.R = numpy.diag([
            0.03**2,
            0.03**2,
            0.08**2
        ])

        self.accelerationstd = 2.0
        self.last_time = None
        self.initialized = False
        self.maxTrackingGap = 0.5


    def initialize(
        self,
        t,
        measurement
    ):
        x, y, z = measurement

        self.measurementCount = 1
        self.finalIntercept = None

        self.state[:] = [
            x,
            y,
            z,
            0.0,
            0.0,
            0.0
        ]

        self.P = self.initialP.copy()

        self.last_time = t
        self.initialized = True


    def predict(
        self,
        dt
    ):
        F = numpy.eye(6)

        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        gravityEffect = numpy.array([
            0.0,
            -0.5 * GRAVITY * dt**2,
            0.0,
            0.0,
            -GRAVITY * dt,
            0.0
        ], dtype=numpy.float64)

        self.state = (
            F @ self.state
            + gravityEffect
        )

        q = self.accelerationstd**2

        Q = numpy.zeros(
            (6, 6)
        )

        for positionIndex in range(3):
            velocityIndex = (
                positionIndex
                + 3
            )

            Q[
                positionIndex,
                positionIndex
            ] = (
                0.25
                * dt**4
                * q
            )

            Q[
                positionIndex,
                velocityIndex
            ] = (
                0.5
                * dt**3
                * q
            )

            Q[
                velocityIndex,
                positionIndex
            ] = (
                0.5
                * dt**3
                * q
            )

            Q[
                velocityIndex,
                velocityIndex
            ] = (
                dt**2
                * q
            )

        self.P = (
            F
            @ self.P
            @ F.T
            + Q
        )


    def correct(
        self,
        measurement
    ):
        z = numpy.asarray(
            measurement,
            dtype=numpy.float64
        )

        fix = (
            z
            - self.H @ self.state
        )

        S = (
            self.H
            @ self.P
            @ self.H.T
            + self.R
        )

        mahalanobisSquared = (
            fix.T
            @ numpy.linalg.inv(S)
            @ fix
        )

        if self.measurementCount >= 3:
            if mahalanobisSquared > 11.34:
                return False

        K = (
            self.P
            @ self.H.T
            @ numpy.linalg.inv(S)
        )

        self.state = (
            self.state
            + K @ fix
        )

        I = numpy.eye(6)

        self.P = (
            (I - K @ self.H)
            @ self.P
        )

        return True


    def update(
        self,
        t,
        measurement
    ):
        if not self.initialized:
            self.initialize(
                t,
                measurement
            )

            return None

        dt = (
            t
            - self.last_time
        )

        if dt <= 0:
            return None

        if dt > self.maxTrackingGap:
            print(
                f"New trajectory detected "
                f"(tracking gap = {dt:.2f}s)"
            )

            self.initialize(
                t,
                measurement
            )

            return None

        self.predict(
            dt
        )

        accepted = self.correct(
            measurement
        )

        if accepted:
            self.measurementCount += 1

        self.last_time = t

        return self.state.copy()


    def predictTargetPosition(
        self,
        seconds
    ):
        (
            x,
            y,
            z,
            vx,
            vy,
            vz
        ) = self.state

        targetX = (
            x
            + vx * seconds
        )

        targetY = (
            y
            + vy * seconds
            - 0.5
            * GRAVITY
            * seconds**2
        )

        targetZ = (
            z
            + vz * seconds
        )

        return numpy.array([
            targetX,
            targetY,
            targetZ
        ], dtype=numpy.float64)


    def findIntercept(
        self,
        currentYaw=0.0,
        currentPitch=0.0,
        launcherPosition=LAUNCHER_POSITION,
        tennisBallSpeed=TENNIS_BALL_SPEED,
        processingLatency=PROCESSING_LATENCY,
        launchDelay=LAUNCH_DELAY,
        maxTime=2.0,
        searchStep=0.002
    ):
        """
collision poit between the balls
        """

        if not self.initialized:
            return None

        gravityVector = numpy.array([
            0.0,
            -GRAVITY,
            0.0
        ], dtype=numpy.float64)


        def interceptError(
            interceptTime
        ):
            targetPoint = (
                self.predictTargetPosition(
                    interceptTime
                )
            )

            # Gimbal delay depends on the required firing direction,
            # while firing direction itself depends on available
            # tennis-ball flight time.
            #
            # Iterate a few times until those estimates agree.
            gimbalDelay = 0.0

            targetYaw = currentYaw
            targetPitch = currentPitch

            requiredVelocity = None
            flightTime = None

            for _ in range(10):

                systemDelay = (
                    processingLatency
                    + gimbalDelay
                    + launchDelay
                )

                flightTime = (
                    interceptTime
                    - systemDelay
                )

                if flightTime <= 0:
                    return (
                        None,
                        None,
                        None,
                        None,
                        None,
                        None
                    )

                requiredVelocity = (
                    targetPoint
                    - launcherPosition
                    - 0.5
                    * gravityVector
                    * flightTime**2
                ) / flightTime

                vx = requiredVelocity[0]
                vy = requiredVelocity[1]
                vz = requiredVelocity[2]

                targetYaw = numpy.arctan2(
                    vx,
                    -vz
                )

                horizontalSpeed = numpy.sqrt(
                    vx**2
                    + vz**2
                )

                targetPitch = numpy.arctan2(
                    vy,
                    horizontalSpeed
                )

                newGimbalDelay = (
                    estimateGimbalTime(
                        currentYaw,
                        currentPitch,
                        targetYaw,
                        targetPitch
                    )
                )

                if abs(
                    newGimbalDelay
                    - gimbalDelay
                ) < 0.0001:
                    gimbalDelay = (
                        newGimbalDelay
                    )
                    break

                gimbalDelay = (
                    newGimbalDelay
                )


            systemDelay = (
                processingLatency
                + gimbalDelay
                + launchDelay
            )

            flightTime = (
                interceptTime
                - systemDelay
            )

            if flightTime <= 0:
                return (
                    None,
                    None,
                    None,
                    None,
                    None,
                    None
                )

            requiredVelocity = (
                targetPoint
                - launcherPosition
                - 0.5
                * gravityVector
                * flightTime**2
            ) / flightTime

            requiredSpeed = numpy.linalg.norm(
                requiredVelocity
            )

            error = (
                requiredSpeed
                - tennisBallSpeed
            )

            return (
                error,
                targetPoint,
                requiredVelocity,
                flightTime,
                gimbalDelay,
                systemDelay
            )






        startTime = (
            processingLatency
            + launchDelay
            + 0.005
        )

        times = numpy.arange(
            startTime,
            maxTime + searchStep,
            searchStep
        )

        previousTime = None
        previousError = None

        for currentTime in times:

            (
                currentError,
                _,
                _,
                _,
                _,
                _
            ) = interceptError(
                currentTime
            )

            if currentError is None:
                continue

            if previousError is not None:

                if (
                    previousError
                    * currentError
                    <= 0
                ):
                    low = previousTime
                    high = currentTime

                    for _ in range(30):

                        mid = (
                            low
                            + high
                        ) / 2.0

                        (
                            midError,
                            _,
                            _,
                            _,
                            _,
                            _
                        ) = interceptError(
                            mid
                        )

                        (
                            lowError,
                            _,
                            _,
                            _,
                            _,
                            _
                        ) = interceptError(
                            low
                        )

                        if (
                            lowError is None
                            or midError is None
                        ):
                            break

                        if (
                            lowError
                            * midError
                            <= 0
                        ):
                            high = mid
                        else:
                            low = mid

                    interceptTime = (
                        low
                        + high
                    ) / 2.0

                    (
                        _,
                        targetPoint,
                        launchVelocity,
                        flightTime,
                        gimbalDelay,
                        systemDelay
                    ) = interceptError(
                        interceptTime
                    )

                    if launchVelocity is None:
                        return None

                    launchSpeed = (
                        numpy.linalg.norm(
                            launchVelocity
                        )
                    )

                    if launchSpeed <= 0:
                        return None

                    direction = (
                        launchVelocity
                        / launchSpeed
                    )

                    vx = launchVelocity[0]
                    vy = launchVelocity[1]
                    vz = launchVelocity[2]

                    yawRadians = numpy.arctan2(
                        vx,
                        -vz
                    )

                    horizontalSpeed = numpy.sqrt(
                        vx**2
                        + vz**2
                    )

                    pitchRadians = numpy.arctan2(
                        vy,
                        horizontalSpeed
                    )

                    yawDegrees = numpy.degrees(
                        yawRadians
                    )

                    pitchDegrees = numpy.degrees(
                        pitchRadians
                    )

                    return {
                        "point": targetPoint,

                        "interceptTime":
                            interceptTime,

                        "systemDelay":
                            systemDelay,

                        "processingLatency":
                            processingLatency,

                        "gimbalDelay":
                            gimbalDelay,

                        "launchDelay":
                            launchDelay,

                        "flightTime":
                            flightTime,

                        "launchVelocity":
                            launchVelocity,

                        "direction":
                            direction,

                        "yawRadians":
                            yawRadians,

                        "pitchRadians":
                            pitchRadians,

                        "yawDegrees":
                            yawDegrees,

                        "pitchDegrees":
                            pitchDegrees
                    }

            previousTime = (
                currentTime
            )

            previousError = (
                currentError
            )

        return None


    def getFinalIntercept(
        self,
        currentYaw=0.0,
        currentPitch=0.0
    ):
        # Once locked, always return the same prediction
        # for this trajectory.
        if self.finalIntercept is not None:
            return self.finalIntercept

        # Give Kalman a few measurements to learn velocity.
        if (
            self.measurementCount
            < self.minMeasurementsForIntercept
        ):
            return None

        intercept = self.findIntercept(
            currentYaw=currentYaw,
            currentPitch=currentPitch
        )

        if intercept is None:
            return None

        self.finalIntercept = intercept

        return self.finalIntercept