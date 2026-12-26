# SMARTPHONE-BASED-INERTIAL-NAVIGATION-AND-TRAJECTORY-TRACKING-FOR-A-FOUR-WHEEL-ROBOT
This project is a four-wheel robot that follows a path drawn by the user on a laptop dashboard. An Android phone mounted on the robot acts as its navigation unit and camera. The phone uses its motion sensors to estimate the position and heading of the robot through an inertial navigation system (INS). Phone GPS is available as a separate mode .
SMARTPHONE-BASED INERTIAL NAVIGATION AND TRAJECTORY TRACKING FOR A FOUR-WHEEL ROBOT
INDEX
INTRODUCTION	2
1. INERTIAL NAVIGATION SYSTEM	2
1.1 INTRODUCTION	2
1.2 PHONE SENSORS	3
1.3 COORDINATE FRAMES	4
1.4 CALIBRATION AND TIMING	4
1.5 INITIAL ORIENTATION	5
1.6 TRACKING THE ORIENTATION	6
1.7 POSITION AND DRIFT	6
1.8 ERROR-STATE KALMAN FILTER	7
1.9 WHEELED ROBOT MODEL	9
1.10 USING LOCATION FIXES	10
2. TRAJECTORY MAPPING AND GEOREFERENCING	11
2.1 COORDINATE SYSTEM	11
2.2 ROBOT POSE	11
2.3 NAVIGATION PARAMETERS	12
2.4 GEOGRAPHICAL LOCATION	12
2.5 GLOBAL, LOCAL AND ROBOT REFERENCE FRAMES	12
2.6 ROTATION MATRICES AND COORDINATE TRANSFORMATIONS	13
2.7 GEOREFERENCING	15
2.8 THE COMPLETE TRANSFORMATION PIPELINE	16
2.9 OUR GRID MATHEMATICS	17
3. CAMERA ACQUISITION AND TRAJECTORY TRACKING	17
3.1 CAMERA ACQUISITION	17
3.2 VIDEO STREAMING	18
3.3 TRAJECTORY TRACKING	18
3.4 PATH DRAWING AND SIMPLIFICATION	18
3.5 ALIGNMENT WITH THE PATH	19
3.6 LOOK-AHEAD STEERING	19
3.7 TURNING AT CORNERS	19
3.8 WHEEL SPEEDS AND MOTOR PWM	20
3.9 LIVE POSE FROM THE PHONE	20
3.10 DRY RUN	20
3.11 STOPPING CONDITIONS	20
3.12 RESULTS	21
4. ROBOT HARDWARE DEVELOPMENT	21
4.1 INTRODUCTION	21
4.2 HARDWARE ARCHITECTURE	21
4.3 COMPONENTS USED	22
4.4 CIRCUIT CONNECTIONS	23
4.5 POWER SUPPLY	24
4.6 ASSEMBLY	24
REFERENCES	24
SHORTCOMINGS AND SOLUTIONS	26
GITHUB REPOSITORY	26
CONCLUSION	26
INTRODUCTION
This project is a four-wheel robot that follows a path drawn by the user on a laptop dashboard. An Android phone mounted on the robot acts as its navigation unit and camera. The phone uses its motion sensors to estimate the position and heading of the robot through an inertial navigation system (INS). Phone GPS is available as a separate mode for comparison. The laptop server compares the live position with the drawn path and sends speed and turning commands over Bluetooth Low Energy to an ESP32, which controls the four motors through two motor driver modules. This report explains the INS, the trajectory mapping, the camera and trajectory tracking, and the robot hardware.
1. INERTIAL NAVIGATION SYSTEM
1.1 INTRODUCTION:
1.1.1 How the INS Works:
The inertial measurement unit (IMU) of the phone supplies acceleration and rotation readings. The inertial navigation system (INS) turns these readings into an estimate of position, speed and heading.

The planned path, robot controls and camera video do not tell the INS how far the robot has moved. The planned and estimated positions are kept separate. Otherwise, wheel slip, weak turns or a stalled motor would be hidden.
1.1.2 Other Information Used:
Input	Use
Magnetic field and gravity	Set the first heading. The gyroscope then tracks the heading
GNSS or fused location	Sets the starting point on Earth. Later fixes can make small position corrections
Periods of rest	Allow gravity and gyroscope offsets to be checked again and stop false movement
Wheeled movement	Sideways and vertical movement are assumed to be negligible. No encoder measures the wheel speed
1.2 PHONE SENSORS:
1.2.1 What Each Sensor Measures:
Sensor	Unit	Meaning
Accelerometer	m/s²	Specific force along each phone axis, including the support force at rest
Gyroscope	rad/s	Rotation rate around each axis, used to update the orientation
Magnetometer	μT	Local magnetic field. Nearby motors and metal can distort it
GNSS	degrees, m	Latitude and longitude from satellites, with an estimated accuracy
Fused location	degrees, m	Android estimate that can combine several sources, including GNSS
The app shows which sensors are available, their live readings and the selected localization mode:

1.2.2 Specific Force and Gravity:
An accelerometer does not measure true acceleration directly. Even at rest, it measures the support force that balances gravity. If a is the true acceleration, g is gravity and f is the specific force:

With down as positive, a level phone at rest reads f = (0, 0, −9.78836) m/s² in robot axes. Adding gravity gives zero acceleration.
1.2.3 What the Sensors Cannot Show:
A phone at rest and a phone moving smoothly in a straight line at 0.30 m/s can give the same accelerometer and gyroscope readings. The INS therefore needs the starting speed and the history of acceleration. Vibration is only indirect evidence that the robot is moving.
1.3 COORDINATE FRAMES:
1.3.1 Phone, Robot and Map Frames:
The phone is mounted upright, with the charging port down and the rear camera facing forward. The robot uses forward, right, down (FRD) axes. Navigation uses north, east, down (NED), which the dashboard rearranges into east, north, up (ENU).

1.3.2 Converting Phone Axes to Robot Axes:
The screen faces backward, so forward is negative phone Z. The charging port points down, so down is negative phone Y. The same conversion is used for the accelerometer and gyroscope:

Robot axis	Matrix row for phone (X, Y, Z)	Result for (0.1, 9.8, −0.4)
Forward	[0, 0, −1]	+0.4
Right	[1, 0, 0]	+0.1
Down	[0, −1, 0]	−9.8
Heading and direction of travel are different. A robot facing east can reverse towards the west. Its heading stays at 90° while its forward speed becomes negative.
1.4 CALIBRATION AND TIMING:
1.4.1 Sensor Calibration:
An offset shifts every reading, and a scale error stretches it. The app subtracts the offset of each axis and multiplies the accelerometer reading by a scale factor:

Stored value	Phone X	Phone Y	Phone Z
Accelerometer offset (m/s²)	0.399062	−0.155679	0.167752
Accelerometer scale	1.000380	1.004061	1.001456
Gyroscope offset (rad/s)	−0.00001825	0.00000012	−0.00000842
1.4.2 Calibration Example:
The mean of the first 40 accelerometer readings of a straight run was (0.39598, 9.23604, 3.03853) m/s².
Phone Z = 1.001456 × (3.03853 − 0.167752) = 2.87496 m/s²
Calibrated phone vector = (−0.00308, 9.42986, 2.87496)
Robot vector = (−2.87496, −0.00308, −9.42986)
The large forward value is caused by the tilt of the phone, so it must not be treated as forward movement.
1.4.3 Sensor Timing:
The time step is calculated from the sensor timestamps in nanoseconds:

For example, 10,022,408 ns is about 0.0100224 s. Each gyroscope reading is used with the latest accelerometer reading. Invalid or out of order readings are rejected. The motion window is reset if the time step, or the gap between the two sensors, exceeds 0.15 s.
The median gyroscope interval was about 10.02 ms in the straight run and 5.01 ms in the S-shaped run. The dashboard receives data about every 50 ms.
1.5 INITIAL ORIENTATION:
1.5.1 Roll and Pitch:
Roll is rotation about the forward axis, pitch raises or lowers the front, and yaw turns the robot about the vertical. Gravity gives only the roll and pitch:

For the example in Section 1.4.2, the roll is about 0.019° and the pitch is about −16.96°. If at least 20 gyroscope readings below 0.08 rad/s are available, their average is used as the starting gyroscope offset.
1.5.2 Initial Heading:
The heading is found from gravity and the magnetic field, using the direction of the rear camera. No camera image is used:


D is the magnetic declination in degrees, taken from the geomagnetic model in Android. For example, a magnetic heading of 89° and a declination of +2° give a true heading of 91°.
1.5.3 Checks Before Starting:
Check	Condition
Stillness	At least 2 s with rotation below 0.05 rad/s and acceleration within 0.6 m/s² of gravity
Sensor quality	Readings within 0.5 s, medium or better magnetic accuracy, a field of 25 to 65 μT and a horizontal projection of at least 0.7
Location fix	At most 10 s old, with a reported accuracy of 50 m or better
1.6 TRACKING THE ORIENTATION:
1.6.1 Quaternions:
A quaternion stores an orientation in four numbers. It avoids the problems that occur at certain angles when roll, pitch and yaw are updated directly. For a rotation by an angle alpha about a unit axis n, the quaternion and the starting orientation are:

Two quaternions (w, u) and (s, v), each with a scalar and a vector part, are combined using:

1.6.2 Gyroscope Update:
The remaining gyroscope offset is removed and the result is multiplied by the time step to get a small rotation:


Dividing by the length keeps rounding errors from building up. For very small angles, (1, d/2) is used and then normalized.
For example, a yaw rate of 90° per second for 0.02 s adds 1.8°. Fifty such steps turn the robot from north to east without any change in position.
1.7 POSITION AND DRIFT:
1.7.1 Speed and Position from Acceleration:
The specific force is rotated into the map frame using the orientation at the middle of the time step, and gravity is added:

The velocity and position are then updated:

For example, with a velocity of 0.20 m/s and an acceleration of 0.40 m/s² for 0.02 s, the new velocity is 0.208 m/s and the movement is 4.08 mm.
1.7.2 Why Small Errors Grow:
A tilt error of only 1° makes gravity appear as a horizontal acceleration of 9.78836 × sin(1°), which is about 0.171 m/s². Without correction, after 10 s this gives:

The velocity error grows with time, and the position error grows with the square of time. This is why the INS needs corrections.
1.8 ERROR-STATE KALMAN FILTER:
1.8.1 Basic Kalman Filter:
A Kalman filter combines a prediction with a measurement and gives more weight to the more certain one. The uncertainty is described by the variance, which is the square of the standard deviation:

For example, a predicted position of 2 m with variance 0.25 m² and a measurement of 3 m with variance 1 m² give:
K = 0.25/1.25 = 0.20
New position = 2 + 0.20 × 1 = 2.20 m
New variance = 0.80 × 0.25 = 0.20 m²
This gain gives the smallest combined variance. A noisier measurement has a smaller effect.

1.8.2 How the ESKF Works:
Orientation is not linear, so a basic Kalman filter does not suit it. The error-state Kalman filter (ESKF) keeps the main estimate, called the nominal state, and estimates only its small errors. The cycle repeats with the gyroscope readings:

The app uses this filter for corrections at rest. Location fixes follow the separate rules in Section 1.10.
1.8.3 The 15 Error States:
The nominal state has 16 values. The quaternion has four values but only three independent rotations, so there are 15 errors:

Index	Error	Unit	Effect
0 to 2	Position	m	Estimated point is shifted
3 to 5	Velocity	m/s	False or missed movement
6 to 8	Small rotation	rad	Tilt makes gravity look like movement
9 to 11	Accelerometer bias	m/s²	Constant acceleration error
12 to 14	Gyroscope bias	rad/s	Orientation error builds up
The 15 × 15 covariance matrix P stores the variance of each error and how the errors are related. Its main starting values are:
Quantity	Starting uncertainty
Position north, east, down	Variance of 4, 4 and 1 m²
Velocity north, east, down	Variance of 0.25, 0.25 and 0.04 (m/s)²
Roll, pitch, yaw	Standard deviation of 4°, 4° and 20°
1.8.4 Predicting the Uncertainty:
Between corrections, the errors change as follows, where R is the rotation matrix and the cross symbol marks a cross-product matrix:

These relations form the matrix Φ, which updates the covariance. The second step keeps the matrix symmetric:

The process noise Q adds the sensor uncertainty at every step:
Noise density in code	Forward	Right	Down
Accelerometer	0.00280	0.00165	0.00159
Gyroscope	0.000119	0.000117	0.000153
Accelerometer bias	0.00025	0.00025	0.00025
Gyroscope bias	0.000015	0.000015	0.000015
Each value is squared and multiplied by the time step. For example, 0.00280² × 0.01 = 7.84 × 10⁻⁸ (m/s)².
1.8.5 Applying a Correction:
A measurement is compared with its predicted value to find the residual r. The gain K then gives the error estimate:


The code applies the measurements one at a time, which avoids a matrix inverse. Position, velocity and bias corrections are added directly. The rotation correction is applied to the quaternion:

The accelerometer bias is limited to ±0.35 m/s² and the gyroscope bias to ±0.02 rad/s. The covariance is an internal weighting aid and not a guaranteed limit on the position error.
1.9 WHEELED ROBOT MODEL:
1.9.1 Processing Steps:
The robot has wheels, so the INS allows movement only along its forward direction, with a positive speed for forward and a negative speed for reverse. Sideways slip is ignored.

1.9.2 Heading and Smoothing:
The change of heading is calculated without a jump at 360°. For example, going from 359° to 1° gives +2° and not −358°. Each movement uses the heading at the middle of the step:

The forward acceleration and turning rate are smoothed to reduce noise:

Here d is the smoothed forward acceleration and w is the smoothed turning rate. For a time step of 0.02 s, k is about 0.1813, so an acceleration of 0.40 m/s² first appears as 0.0725 m/s².
1.9.3 Detecting Rest and Turns:
The app checks the last 0.20 s of readings, using 4 to 50 samples. V and U measure the variation of the specific force, and W measures the rotation:

State	Condition
Rest	V below 0.135, W below 0.019 and mean force within 0.65 m/s² of gravity. V may reach 0.25 if the forward variation is below 0.055 and U is below 0.045
Rest restarts	The rest timer starts again if the mean force changes by more than 0.065 m/s²
Possible pivot	Smoothed turning rate above 0.18 rad/s, or rotation about another axis above 0.22 rad/s
During a pivot, the position is held while the gyroscope continues to track the heading.
1.9.4 Speed and Position:
The speed s is non-zero only when the app detects driving from floor vibration or a clear launch. Otherwise, it is set to zero. The position on the map is then updated:

1.9.5 Corrections at Rest:
When the robot is at rest, the following corrections are applied at least 0.10 s apart:
Correction	What it does
Zero velocity update (ZUPT)	Sets the velocity to zero, with a standard deviation of 0.025 m/s
Zero angular rate update (ZARU)	Uses the mean gyroscope reading to correct its bias, with a standard deviation of 0.002 rad/s. It is rejected if its error score exceeds 11.34
Levelling	Recalculates roll and pitch from gravity and keeps the yaw
1.10 USING LOCATION FIXES:
1.10.1 Accepting a Fix:
Android reports horizontal accuracy as a radius with about 68% confidence, so an accuracy of 5 m does not mean the error is exactly 5 m. The app therefore uses a larger, cautious uncertainty, where a is the reported accuracy in metres.
Stage	Rule
Checks	Valid coordinates, accuracy of 50 m or better, at most 3 s old and within 1 s of the latest gyroscope reading. Fixes must be at least 1 s apart. A different source within 4 s must be clearly more accurate
First fix	Sets the starting point and a horizontal variance of σ², where σ is the larger of 3 and 2a
Later fixes	Converted to metres, adjusted for their delay and compared with the estimated position to give the residual r
1.10.2 Consistency Check:
A later fix is rejected if its normalized innovation squared (NIS) is above 16:

For example, S = 100 m² on both axes and a residual of (3, 4) m give NIS = 25/100 = 0.25, which passes. However, if the first fix and the new fix both have an accuracy of 5 m, the residual must also exceed √50 = 7.07 m. This 5 m residual therefore does not move the position.
1.10.3 Limited Position Correction:
The position is corrected only after at least 0.3 s of movement. Here D is the length of the residual, T is the sum of the north and east variances, and t is the time between fixes, limited to 2 s:


This gain is a practical rule that limits the effect of a single fix. It changes only the position, not the velocity, orientation or covariance.
2. TRAJECTORY MAPPING AND GEOREFERENCING
2.1 COORDINATE SYSTEM:
A two-dimensional Cartesian coordinate system represents a location as (x, y), measured from a reference point called the origin along two perpendicular axes, generally in metres.
Three quantities are used in trajectory tracking:
Quantity	Meaning
Position	Current location relative to an origin
Distance	Total length of the travelled path
Displacement	Change between initial and final positions

2.2 ROBOT POSE:
Knowing the position of the robot is not enough for navigation. We also need to know which direction it is facing. The combination of position and orientation is called pose.
Pose = (x, y, theta)
2.3 NAVIGATION PARAMETERS:
For our project, we use the navigation heading convention:
Heading	Direction
0°	North
90°	East
180°	South
270°	West
This convention is clockwise from north. Standard mathematical angles are usually anticlockwise from positive X. We must account for this difference in our motion equations.
2.4 GEOGRAPHICAL LOCATION:
A Cartesian plane gives the position of our robot relative to an origin, but not where it is physically present on Earth. For this, we use latitude and longitude.
Latitude: Measures angular position north or south of the equator. Range: −90° to +90°
Longitude: Measures angular position east or west of the prime meridian. Range: −180° to +180°

2.5 GLOBAL, LOCAL AND ROBOT REFERENCE FRAMES:
A reference frame defines the origin and orientation of the axes from which measurements are made. The same physical point can have different coordinates when viewed from different reference frames. Our project uses four reference frames:
Reference frame	Coordinates	Unit
Global geographical frame	Latitude, longitude, altitude	Degrees, metres
Local navigation frame	East, North, Up	Metres
Robot body frame	Forward, lateral, vertical	Metres
Dashboard screen frame	Horizontal and vertical pixels	Pixels
The global reference frame allows us to identify a position anywhere on Earth, but performing robot navigation directly using angular coordinates is inconvenient. That is why we establish a local reference frame, ENU (East, North, Up), at a selected geographical reference position.
2.5.1 Robot Reference Frame:
Unlike the local navigation frame, the robot body frame moves and rotates with the robot.
Suppose the robot moves a distance d at heading theta:

The updated robot position becomes:
x(new) = x(old) + d sin(theta)
y(new) = y(old) + d cos(theta)
2.5.2 Dashboard Reference Frame:
Cartesian coordinates and computer screen coordinates follow different conventions:

If we ignore this difference, our dashboard would display northward movement as downward movement.
2.6 ROTATION MATRICES AND COORDINATE TRANSFORMATIONS:
Our trajectory tracking algorithm mainly depends on the transformation from the reference frame in which we receive data to the reference frame in which we need it.
Converting between these frames requires two mathematical operations:
•Rotation: Aligning the coordinate axes.
•Translation: Accounting for the difference between origins.
2.6.1 Translation:
Translation changes the position of a point without rotating it. In matrix notation:

2.6.2 Rotation:
Rotation changes the orientation of a point around an origin while preserving its distance from that origin. For an anticlockwise rotation by an angle theta, the 2D rotation matrix gives:

However, our robot heading and conventional mathematical notation are not the same:
Conventional mathematics	Our robot
0° points east	0° points north
Positive rotation is anticlockwise	Positive heading is clockwise
X-axis is the angular reference	North is the angular reference
Therefore, the conventional mathematical angle psi is related to our robot heading theta by:

In reality, our robot does not always remain at the map origin. Therefore, we combine both translation and rotation. Let the current position of the robot be:

Let a point in the robot's body frame be:

The complete transformation is:

2.6.3 Inverse coordinate transformation:
When the user draws a curve on the dashboard, its points are stored in the map frame. However, the robot needs to know the direction of a target point relative to its current orientation. Therefore, we must perform the inverse transformation. Rearranging the complete transformation, we get:

A useful property of rotation matrices is:

Therefore:

2.7 GEOREFERENCING:
Georeferencing is the process of establishing a relationship between a local coordinate system and a known geographical reference system. For our robot, suppose its initial position is:

We assign this position to the centre of our local grid, (X, Y) = (0, 0). A properly georeferenced metric grid requires:
Parameter	Our implementation
Geographical reference system	WGS84
Reference origin	Initial robot location
Axis orientation	East and North
Measurement unit	Metres
Earth is not perfectly spherical. Its rotation causes it to bulge around the equator and flatten near the poles.
We use an ellipsoid for our project, as it provides a more accurate mathematical representation for navigation. An ellipsoid has two important radii:
•Semi-major axis a: Equatorial radius.
•Semi-minor axis b: Polar radius.
2.7.1 WGS84:
WGS84 (World Geodetic System 1984) is a global geodetic reference system widely used in satellite navigation. It provides a consistent mathematical foundation for converting GNSS geographical coordinates into local metric coordinates. Its constants are:
Parameter	Symbol	Value
Semi-major axis	a	6,378,137 m
Semi-minor axis	b	6,356,752.314 m
First eccentricity squared	e²	0.006694379990

2.7.2 Geodetic latitude:
Geodetic latitude is the angle between the equatorial plane and the line perpendicular to the reference ellipsoid at that point.
Our geographical latitude is interpreted as geodetic latitude, so ordinary spherical trigonometry is not sufficient for rigorous geographical transformations.
The radius of curvature is:

2.7.3 ENU (East-North-Up):
ENU establishes a local coordinate system at the robot's initial geographical location.
Our dashboard mainly uses E and N.
2.8 THE COMPLETE TRANSFORMATION PIPELINE:
Our application pipeline is as follows:

This requires pose measurements in time order, a suitable controller and continuous updating of the screen.
2.9 OUR GRID MATHEMATICS:
Parameter	Value
Physical map width	10 m
Physical map height	10 m
Canvas width	600 px
Canvas height	600 px
Grid spacing	1 m
Origin	(0,0)
Scale	60 px/m
2.9.1 World-to-screen transformation:

2.9.2 Screen-to-world transformation:

The first transformation displays the robot. The second converts mouse movements into physical trajectory coordinates.
3. CAMERA ACQUISITION AND TRAJECTORY TRACKING
3.1 CAMERA ACQUISITION:
The phone on the robot acts as its camera. The Android application acquires frames with CameraX 1.4.2, converts them to JPEG and streams them over Wi-Fi to the dashboard for live monitoring. The images are not used to calculate the position of the robot.

Setting	Value used
CameraX use case	ImageAnalysis, on a background thread
Resolution	640 × 480 requested, otherwise closest lower, then higher
Backpressure strategy	Keep only the latest frame, so delay does not build up
JPEG output	Quality 60, at most 10 frames per second
Default camera	Rear, started after the camera permission is granted
Each frame is converted to a bitmap, resized if its longest side exceeds 640 pixels, rotated upright using the angle reported by CameraX and stored as the latest JPEG. The phone displays the acquisition rate, resolution and JPEG size.
When the camera is switched, the previous camera is released and its late frames are discarded. If the switch fails, the application tries to restore the previous camera. INS processing is not affected.
3.2 VIDEO STREAMING:
An HTTP server on port 8080 of the phone sends the video as MJPEG to at most three connections. A stream closes if no new frame arrives for 5 s.
Address	Function
/video	Continuous MJPEG stream
/shot.jpg	Single JPEG image
/settings/ffc?set=on or off	Selects the front or rear camera
The dashboard finds the phone's IP address from the navigation packets, reconnects after 2.5 s if the stream fails, and provides camera selection and a 180° rotation.
3.3 TRAJECTORY TRACKING:
Drawn path → Waypoints → Path frame → Tracking controller → Velocity command → Wheel PWM
The laptop server compares the path with the live phone pose and sends velocity commands to the ESP32 over Bluetooth Low Energy.
3.4 PATH DRAWING AND SIMPLIFICATION:
Points are recorded at least 1 cm apart on a 600 × 600 pixel canvas and converted into metres, where M is the selected map size of 5 to 100 m:

The Ramer-Douglas-Peucker algorithm keeps only the points that define the shape. A point P is kept as a waypoint when it is the farthest from the segment A to B and its distance d is more than 5 cm:

Waypoints that create legs shorter than 0.30 m are then removed. The server accepts 2 to 101 waypoints, segments of at least 0.16 m and a total length of at most 5 m. Presets are a 1.2 m straight line and right and left L paths with 1.2 m legs.
3.5 ALIGNMENT WITH THE PATH:
The robot is placed facing along the first leg. Its starting position (E0, N0) and heading theta0 are matched with the first waypoint and the direction of the first leg. Every later phone pose is converted into the path frame:

3.6 LOOK-AHEAD STEERING:
The robot at P steers towards a target T on the current leg from A to B, 0.30 m ahead of its projected position. The sideways distance from the leg is the cross-track error:


The heading error e gives the required yaw rate omega. The wrap function keeps angles between −180° and +180°:

The normal speed is 0.30 m/s. It is reduced near a sharp corner or the end of the path:

3.7 TURNING AT CORNERS:
Condition	Action
Bend below 25°	Drives into the next leg without stopping
Bend of 25° or more	Turns on the spot
Bend of 50° or more	First slows to 0.15 m/s and begins to turn while rolling
Heading error above 25° on a leg	Turns on the spot to face the path, unless close to the end of the leg
Because the robot continues to rotate briefly after a stop command, the turn is stopped early according to the measured turn rate in degrees per second:

It then waits 0.5 s before the next leg. The run is complete at the end of the last leg or within 0.10 m of the final waypoint. For a last leg shorter than 0.33 m, this distance is 30% of its length.
3.8 WHEEL SPEEDS AND MOTOR PWM:
The ESP32 converts the velocity v and yaw rate omega into wheel speeds, with a track width b of 0.20 m. If a wheel exceeds 0.30 m/s, both are scaled down equally before conversion to PWM:

For example, v = 0.30 m/s and omega = 0.50 rad/s give a left PWM of 120 and a right PWM of 86. When turning on the spot, the two sides rotate in opposite directions:

The pivot PWM is limited to 200. If the robot does not rotate for 1.2 s, the server raises it by 20, up to the selected limit. At the limit, the robot rolls forward briefly and tries again, up to three times.
3.9 LIVE POSE FROM THE PHONE:
The phone sends its position, heading and speed as JSON packets over UDP port 5005. In INS mode, a packet is accepted only if the change of pose is physically possible, in metres, radians and seconds:

Ten accepted packets are required before a run. If packets are delayed for 0.35 s to 1 s, depending on the remaining distance or turn, the run pauses. False forward movement caused by vibration is ignored while the robot turns on the spot.
3.10 DRY RUN:
A path can be tested with the motors off, using either the live phone pose or this motion model with a time step of 0.1 s:

3.11 STOPPING CONDITIONS:
Condition	Limit
Cross-track error	More than 1.0 m
No forward progress	Less than 2.5 cm in 2.5 s
Turn on the spot	12 s
Total run time	120 s
Dashboard connection lost	0.65 s
No command received by the ESP32	0.4 s
3.12 RESULTS:
The dashboard shows the planned path, the actual path, the progress and the travelled distance. INS and phone GPS start from zero together, and the displacement D of each is compared with a taped distance:

Each test is saved, and the mean error, RMSE and largest error are shown for both.
The dashboard after a completed run is shown below. Orange is the planned path, blue is the INS trail and green is the phone GPS trail:

4. ROBOT HARDWARE DEVELOPMENT
4.1 INTRODUCTION:
Our robot has four wheels and uses differential drive. It moves forward, moves in reverse or turns on the spot depending on the direction in which its left and right motors run. An ESP32 controls the motors through two motor driver modules.
4.2 HARDWARE ARCHITECTURE:
4.2.1 How the Hardware Works:
The ESP32 receives velocity and yaw rate commands over Bluetooth Low Energy (BLE). It converts them into direction signals and PWM signals for two TB6612FNG motor driver modules. Each module controls two motors, so each of the four motors has its own channel.
The ESP32 pins do not power the motors directly. The motor drivers switch the high current that the motors need. The motors run from the battery, while the ESP32 and the logic side of the drivers use a lower, regulated voltage.
4.2.2 Four-Wheel Differential Drive:
The robot has two motors on the left and two on the right. To move straight, both sides drive in the same direction. To turn on the spot, the two sides drive in opposite directions. Because of the way a motor is mounted and wired, it may spin the opposite way to what is expected. We corrected this in the motor control code.
4.2.3 Hardware Block Diagram:

4.3 COMPONENTS USED:
4.3.1 Component List:
Component	Purpose
ESP32 D0WD V3 development board	Main controller, BLE communication, direction and PWM signals
TB6612FNG module (2)	Motor driver with two channels per module
BO geared DC motor (4)	Wheel rotation
2-cell battery	Main power source
LM2596 buck converter	Lowers the battery voltage to 5 V to power the ESP32
Chassis and wheels	Body of the robot
4.3.2 ESP32 Pinout:

4.3.3 TB6612FNG Motor Driver Pinout:

4.3.4 LM2596 Buck Converter Pinout:

4.4 CIRCUIT CONNECTIONS:
4.4.1 Motor Driver Connections:
One module drives the two left motors and the other drives the two right motors. This lets us control the direction and speed of each motor separately.
Driver	Input pins	ESP32 GPIO	Output pins	Motor
Left	AIN1, AIN2, PWMA	18, 19, 23	AO1, AO2	Front left
Left	BIN1, BIN2, PWMB	21, 22, 25	BO1, BO2	Rear left
Right	AIN1, AIN2, PWMA	26, 27, 32	AO1, AO2	Front right
Right	BIN1, BIN2, PWMB	16, 17, 33	BO1, BO2	Rear right
Both	STBY	4 (shared)	None	None
4.4.2 Power Connections:
From	To
Battery positive	VM pin of both motor drivers and IN+ of the LM2596
LM2596 OUT+ (5 V)	VIN/5V pin of the ESP32
ESP32 3V3	VCC pin of both motor drivers
Battery negative	Common ground, shared by LM2596 IN− and OUT−, ESP32 GND and the GND pins of both motor drivers
4.5 POWER SUPPLY:
4.5.1 Battery:
The robot runs on a 2-cell battery pack. Its nominal voltage is 7.4 V and it reaches about 8.4 V when fully charged. We chose it because the BO motors we used have an input range of 6 V to 12 V. The battery powers both motor drivers and the LM2596.
4.5.2 ESP32 Supply:
The LM2596 lowers the battery voltage to a steady 5 V and supplies it to the VIN/5V pin of the ESP32.
4.6 ASSEMBLY:
4.6.1 Mounting and Wiring:
We mounted the ESP32, the two motor drivers, the battery and the buck converter on the robot and connected each motor to its driver channel. We kept the motor power, logic power, control signal and motor output wiring separate.
4.6.2 Completed Robot:

REFERENCES
Hardware:
1. Toshiba, “TB6612FNG Dual DC Motor Driver IC” datasheet. https://toshiba.semicon-storage.com/info/docget.jsp?did=10660&prodName=TB6612FNG
2. Espressif Systems, “ESP32-DevKitC V4 Getting Started Guide.” https://docs.espressif.com/projects/esp-idf/en/stable/esp32/hw-reference/esp32/get-started-devkitc.html
3. Espressif Systems, “ESP32 Series Datasheet.” https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf
4. Espressif Systems, “Arduino-ESP32 Documentation.” https://docs.espressif.com/projects/arduino-esp32/en/latest/
5. Espressif Systems, “arduino-esp32 BLE Library.” https://github.com/espressif/arduino-esp32/tree/master/libraries/BLE
6. Texas Instruments, “LM2596 SIMPLE SWITCHER Power Converter” product documentation. https://www.ti.com/product/LM2596
Server and dashboard:
7. FastAPI documentation. https://fastapi.tiangolo.com
8. H. Blidh, “Bleak” Bluetooth Low Energy library documentation. https://bleak.readthedocs.io
9. MDN Web Docs, “Drawing shapes with canvas.” https://developer.mozilla.org/en-US/docs/Web/API/Canvas_API/Tutorial/Drawing_shapes
Camera:
10. Android Developers, “Image analysis” (CameraX). https://developer.android.com/media/camera/camerax/analyze
Trajectory:
11. R. C. Coulter, “Implementation of the Pure Pursuit Path Tracking Algorithm,” CMU-RI-TR-92-01, Carnegie Mellon University, 1992. https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/
12. U. Ramer, “An iterative procedure for the polygonal approximation of plane curves,” Computer Graphics and Image Processing, vol. 1, no. 3, 1972. https://doi.org/10.1016/S0146-664X(72)80017-0
13. D. H. Douglas and T. K. Peucker, “Algorithms for the Reduction of the Number of Points Required to Represent a Digitized Line or its Caricature,” The Canadian Cartographer, vol. 10, pp. 112 to 122, 1973. https://doi.org/10.3138/FM57-6770-U75U-7727
Mapping and GPS:
14. National Geospatial-Intelligence Agency, “Department of Defense World Geodetic System 1984,” NGA.STND.0036, version 1.0.0, 2014.
15. J. Sanz Subirana, J. M. Juan Zornoza and M. Hernández-Pajares, “Transformations between ECEF and ENU coordinates,” ESA Navipedia, 2011. https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates
16. Android Developers, “Location.” https://developer.android.com/reference/android/location/Location
17. Google, “Fused Location Provider API.” https://developers.google.com/location-context/fused-location-provider
INS:
18. P. D. Groves, “Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems,” 2nd ed., Artech House, 2013.
19. J. Solà, “Quaternion kinematics for the error-state Kalman filter,” 2017. https://arxiv.org/abs/1711.02508
20. G. Dissanayake, S. Sukkarieh, E. Nebot and H. Durrant-Whyte, “The aiding of a low-cost strapdown inertial measurement unit using vehicle model constraints for land vehicle applications,” IEEE Transactions on Robotics and Automation, vol. 17, no. 5, pp. 731 to 747, 2001. https://doi.org/10.1109/70.964672
21. I. Skog, P. Händel, J.-O. Nilsson and J. Rantakokko, “Zero-velocity detection: an algorithm evaluation,” IEEE Transactions on Biomedical Engineering, vol. 57, no. 11, pp. 2657 to 2666, 2010. https://doi.org/10.1109/TBME.2010.2060723
22. Android Developers, “Motion sensors.” https://developer.android.com/develop/sensors-and-location/sensors/sensors_motion
23. Android Developers, “GeomagneticField.” https://developer.android.com/reference/android/hardware/GeomagneticField
SHORTCOMINGS AND SOLUTIONS
Significant shortcomings	How we resolved them
Motors did not run even with control signals	Soldered all the header pins on the motor drivers
Left and right motors turned in opposite directions	Reversed both left motors in the code
Motor drivers possibly damaged by reversed battery polarity	Replaced the drivers and checked the polarity before further tests
USB and the 5 V supply could power the ESP32 together	Isolated the power before programming the ESP32
Timed driving without position feedback gave wrong distances and turns	Used the live position and heading from the phone
Robot did not start reliably at low speeds	Set the normal speed to 0.30 m/s
Motors hummed and the robot got stuck while turning	Added a separate pivot PWM that rises in steps up to 200, followed by a short forward roll if still stuck
Bluetooth delays and failures stopped or locked the robot	The robot recovers from short delays, and reconnecting unlocks it once the ESP32 confirms the motors are off
Late Wi-Fi position data stopped the robot on the path	Allowed a short delay based on the remaining distance
One sudden position jump made the server reject all later data	Accepted the new position after 10 consistent packets
INS position drifted while the robot was still	Allowed speed only when driving is detected
INS missed movement after a turn	Detected driving from floor vibration
Vibration during a stuck turn looked like movement and ended the run	Ignored movement while the robot turns on the spot
GPS accuracy of about 3 m to 6 m was too low for 1.2 m paths	Used the INS for tracking and kept GPS as a separate mode for comparison
Camera and map stopped working on another network	The server finds the IP address of the phone automatically
GITHUB REPOSITORY
The Android app, ESP32, server and dashboard code is available at: 
https://github.com/Sai-Prashanth-07/SMARTPHONE-BASED-INERTIAL-NAVIGATION-AND-TRAJECTORY-TRACKING-FOR-A-FOUR-WHEEL-ROBOT
CONCLUSION
Our aim was to show that the proposed INS algorithm works better than phone GPS for this use case. In the run shown in Section 3.12, GPS reported an accuracy of ±3.02 m, which is larger than the width and height of the drawn path, and its trail did not follow the path. The INS trail stayed close to the path and ended with a path error of 0.039 m. This error is based on the INS position and still needs to be confirmed with taped distances. For short paths like this, the INS is a better choice than phone GPS.
