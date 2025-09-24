/*
 * Micromouse: Floodfill Robot (Real Hardware Code)
 * Tailored for ESP32 with TB6612FNG, dual APDS9960 sensors, and N20 encoders.
 *
 * IMPORTANT: You MUST calibrate the values in the "Robot Physical Constants"
 * and "Sensor Calibration" sections for your robot to work correctly.
 */

#include <Arduino.h>
#include <Wire.h>              // For I2C communication
#include <SparkFun_APDS9960.h>   // For the side wall sensors
#include <SparkFun_TB6612.h>     // For the motor driver
#include <queue>

// =================================================================
// ============== CONFIGURABLE START & GOAL SETTINGS ===============
// =================================================================

// --- SET YOUR START POSITION AND HEADING HERE ---
#define START_X 0
#define START_Y 0
#define START_HEADING NORTH // Can be NORTH, EAST, SOUTH, or WEST

// --- SET YOUR GOAL CELLS HERE ---
// For an 8x8 maze, a common goal is the center: {{3,3}, {3,4}, {4,3}, {4,4}}.
struct Point { int x; int y; };
const Point goalCells[] = {{15, 15}};
const int numGoalCells = sizeof(goalCells) / sizeof(Point);

// =================================================================
// =================================================================

// Global variables to hold sensor readings
unsigned int proxL;
unsigned int proxR;
float frontVal;

// --- Pin Definitions ---
#define AIN1 33
#define AIN2 25
#define PWMA 32
#define BIN1 26
#define BIN2 27
#define PWMB 14
#define STBY_PIN 99

#define LEDR 5
#define LEDL 19

#define ENCL_A 35
#define ENCR_A 39

const int trigPin = 0;
const int echoPin = 18;
#define SENSOR_TIMEOUT 50000

#define SDA_LEFT 22
#define SCL_LEFT 23
#define SDA_RIGHT 4
#define SCL_RIGHT 16

// --- Hardware Objects ---
Motor motorLeft = Motor(AIN1, AIN2, PWMA, 1, STBY_PIN);
Motor motorRight = Motor(BIN1, BIN2, PWMB, 1, STBY_PIN);
SparkFun_APDS9960 apdsLeft;
SparkFun_APDS9960 apdsRight;

// --- Robot Physical Constants ---
const float WHEEL_DIAMETER_CM = 3.5;
const float WHEEL_SEPARATION_CM = 11.0;
const int ENCODER_CPR = 355;
const float CM_PER_TICK = (PI * WHEEL_DIAMETER_CM) / ENCODER_CPR;
#define CELL_DISTANCE_CM 30.0

// --- Movement & Control Parameters ---
#define TURN_DEGREES_90 92
#define TURN_DEGREES_180 189
#define FAST_TURN_DEGREES_90 120
#define FAST_TURN_DEGREES_180 230
const int BASE_SPEED = 150;
const int TURN_SPEED = 100;
const int FAST_TURN_SPEED = 80;
const float MOTOR_CORRECTION = 0.93;
float encoderKp = 0.3, encoderKi = 0.0, encoderKd = 0.02;
float encoderError = 0, encoderPrev = 0, encoderInt = 0;
float wallKp = 1.60, wallKi = 0.0, wallKd = 10.0;
float wallError = 0, wallPrev = 0, wallInt = 0;
float encoderPIDValue = 0;
float wallPIDValue = 0;

// --- Sensor Calibration ---
const int LEFT_WALL_THRESHOLD = 5;
const int RIGHT_WALL_THRESHOLD = 5;
const int FRONT_WALL_THRESHOLD = 10;
int RIGHT_WALL_TARGET = 15;
int LEFT_WALL_TARGET = 15;

// --- Global State & Maze Variables ---
volatile long encoderCountLeft = 0;
volatile long encoderCountRight = 0;

const int GRID_SIZE = 16;
int distMap[GRID_SIZE][GRID_SIZE];
uint8_t wallsMap[GRID_SIZE][GRID_SIZE];
bool visited[GRID_SIZE][GRID_SIZE];

#define WALL_N 1
#define WALL_E 2
#define WALL_S 4
#define WALL_W 8

enum Heading { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };
int robotX = 0, robotY = 0;
Heading robotHeading = NORTH;

enum ProgramState { EXPLORING, AWAITING_FAST_RUN, FAST_RUN, FINISHED };
ProgramState currentState = EXPLORING;

#define B_1 13

// --- Function Prototypes ---
void computeFloodfill(int gx, int gy);
void runExploration();
void performFastRun();
void pathReturnToStart();
void attachHardware();
bool nextCellTowardsGoal(int &nx, int &ny);
void senseWallsAtCurrentCell();
void executeMoveTo(int nx, int ny);
void executeMoveToFast(int nx, int ny);
void moveForwardOneCell();
void moveForwardOneCellFast();
void turn(float degrees, int speed);
bool inBounds(int x, int y);
void stopMotors();
void readAllSensors();
float readFrontSensor();
void IRAM_ATTR isrLeftEncoder();
void IRAM_ATTR isrRightEncoder();
void wallPID(unsigned int proxL, unsigned int proxR);
void encoderPID();


// ------------------- Setup -------------------
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Micromouse Hardware Mode Initializing...");

    attachHardware();

    for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
            wallsMap[y][x] = 0;
            distMap[y][x] = 10000;
            visited[y][x] = false;
        }
    }
    for (int y = 0; y < GRID_SIZE; y++) {
        wallsMap[y][0] |= WALL_W;
        wallsMap[y][GRID_SIZE - 1] |= WALL_E;
    }
    for (int x = 0; x < GRID_SIZE; x++) {
        wallsMap[0][x] |= WALL_S;
        wallsMap[GRID_SIZE - 1][x] |= WALL_N;
    }
    
    robotX = START_X;
    robotY = START_Y;
    robotHeading = START_HEADING;
    visited[robotY][robotX] = true;

    computeFloodfill(goalCells[0].x, goalCells[0].y);
    pinMode(B_1, INPUT_PULLUP);

    Serial.println("State: EXPLORING. Ready to map the maze...");
    while(1){
        if(digitalRead (B_1) == HIGH){
            delay(1000);
            break;
        }

    }
}

// ------------------- Main loop -------------------
void loop() {
    switch (currentState) {
        case EXPLORING:
            runExploration();
            break;
        case AWAITING_FAST_RUN:
            stopMotors();
            delay(5000);
            currentState = FAST_RUN; // Auto-start fast run for testing
            break;
        case FAST_RUN:
            performFastRun();
            currentState = FINISHED;
            break;
        case FINISHED:
            stopMotors();
            delay(1000);
            break;
    }
}

// =================================================================
// ================= HARDWARE-SPECIFIC FUNCTIONS ===================
// =================================================================

void attachHardware() {
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, HIGH);
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    pinMode(LEDR, OUTPUT);
    pinMode(LEDL, OUTPUT);

    Wire.begin(SDA_LEFT, SCL_LEFT);
    apdsLeft.init();
    apdsLeft.setProximityGain(PGAIN_2X);
    apdsLeft.enableProximitySensor(false);

    Wire.end();
    Wire.begin(SDA_RIGHT, SCL_RIGHT);
    apdsRight.init();
    apdsRight.setProximityGain(PGAIN_2X);
    apdsRight.enableProximitySensor(false);
    
    Serial.println("Sensors initialized");

    pinMode(ENCL_A, INPUT_PULLUP);
    pinMode(ENCR_A, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCL_A), isrLeftEncoder, FALLING);
    attachInterrupt(digitalPinToInterrupt(ENCR_A), isrRightEncoder, FALLING);

    Serial.println("Hardware attached.");
}

float readFrontSensor() {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    long read_duration = pulseIn(echoPin, HIGH, SENSOR_TIMEOUT);
    if (read_duration == 0) return 40.0;
    return read_duration * 0.0343 / 2.0;
}

void stopMotors() {
    motorLeft.brake();
    motorRight.brake();
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
    motorLeft.drive(leftSpeed);
    motorRight.drive(rightSpeed * MOTOR_CORRECTION);
}

void senseWallsAtCurrentCell() {
    uint8_t cellWalls = wallsMap[robotY][robotX];
    readAllSensors();

    bool leftWall = proxL > LEFT_WALL_THRESHOLD;
    bool rightWall = proxR > RIGHT_WALL_THRESHOLD;
    bool frontWall = frontVal < FRONT_WALL_THRESHOLD;
    
    Serial.print("Sensing at ("); Serial.print(robotX); Serial.print(","); Serial.print(robotY); Serial.println("):");
    if(leftWall) Serial.println(" -> Left Wall");
    if(rightWall) Serial.println(" -> Right Wall");
    if(frontWall) Serial.println(" -> Front Wall");

    if (leftWall) { if (robotHeading == NORTH) cellWalls |= WALL_W; else if (robotHeading == EAST) cellWalls |= WALL_N; else if (robotHeading == SOUTH) cellWalls |= WALL_E; else cellWalls |= WALL_S; }
    if (rightWall) { if (robotHeading == NORTH) cellWalls |= WALL_E; else if (robotHeading == EAST) cellWalls |= WALL_S; else if (robotHeading == SOUTH) cellWalls |= WALL_W; else cellWalls |= WALL_N; }
    if (frontWall) { if (robotHeading == NORTH) cellWalls |= WALL_N; else if (robotHeading == EAST) cellWalls |= WALL_E; else if (robotHeading == SOUTH) cellWalls |= WALL_S; else cellWalls |= WALL_W; }

    wallsMap[robotY][robotX] = cellWalls;

    if ((cellWalls & WALL_N) && inBounds(robotX, robotY + 1)) wallsMap[robotY + 1][robotX] |= WALL_S;
    if ((cellWalls & WALL_E) && inBounds(robotX + 1, robotY)) wallsMap[robotY][robotX + 1] |= WALL_W;
    if ((cellWalls & WALL_S) && inBounds(robotX, robotY - 1)) wallsMap[robotY - 1][robotX] |= WALL_N;
    if ((cellWalls & WALL_W) && inBounds(robotX - 1, robotY)) wallsMap[robotY][robotX - 1] |= WALL_E;
}

void readAllSensors() {
    uint8_t rawValue;
    Wire.end();
    Wire.begin(SDA_LEFT, SCL_LEFT);
    apdsLeft.readProximity(rawValue);
    proxL = map(rawValue,0,255,0,500);

    Wire.end();
    Wire.begin(SDA_RIGHT, SCL_RIGHT);
    apdsRight.readProximity(rawValue);
    proxR = map(rawValue,0,255,0,500);

    frontVal = readFrontSensor();
}

void wallPID(unsigned int proxL, unsigned int proxR) {
    wallError = -(int)proxR + (int)proxL;
    wallInt += wallError;
    float wallDeriv = wallError - wallPrev;
    wallPrev = wallError;
    wallPIDValue = wallKp * wallError + wallKi * wallInt + wallKd * wallDeriv;
}

void encoderPID() {
    encoderError = encoderCountLeft - encoderCountRight;
    encoderInt += encoderError;
    float encoderDeriv = encoderError - encoderPrev;
    encoderPrev = encoderError;
    encoderPIDValue = encoderKp * encoderError + encoderKi * encoderInt + encoderKd * encoderDeriv;
}

void moveForwardOneCell() {
    long targetTicks = CELL_DISTANCE_CM / CM_PER_TICK;
    noInterrupts();
    encoderCountLeft = 0;
    encoderCountRight = 0;
    interrupts();

    encoderInt = 0; encoderPrev = 0; wallInt = 0; wallPrev = 0;

    const float decelerationRate = 24.0;

    while (true) {
        long avgTicks = (encoderCountLeft + encoderCountRight) / 2;
        if (avgTicks >= targetTicks) break;

        float progress = avgTicks / (float)targetTicks;
        int dynamicSpeed = BASE_SPEED - pow(progress, decelerationRate) * (BASE_SPEED - TURN_SPEED);
        dynamicSpeed = constrain(dynamicSpeed, TURN_SPEED, BASE_SPEED);

        readAllSensors();
        if (frontVal < 10) break;

        wallPIDValue = 0;
        bool hasLeftWall = proxL > LEFT_WALL_THRESHOLD;
        bool hasRightWall = proxR > RIGHT_WALL_THRESHOLD;

        if (hasLeftWall && hasRightWall) {
            digitalWrite(LEDL, HIGH); digitalWrite(LEDR, HIGH);
            wallPID(proxL, proxR); 
        } else if (hasRightWall) {
            digitalWrite(LEDL, LOW); digitalWrite(LEDR, HIGH);
            wallError = RIGHT_WALL_TARGET - (float)proxR;
            wallInt += wallError; float wallDeriv = wallError - wallPrev; wallPrev = wallError;
            wallPIDValue = wallKp * wallError + wallKi * wallInt + wallKd * wallDeriv;
        } else if (hasLeftWall) {
            digitalWrite(LEDL, HIGH); digitalWrite(LEDR, LOW);
            wallError = (float)proxL - LEFT_WALL_TARGET;
            wallInt += wallError; float wallDeriv = wallError - wallPrev; wallPrev = wallError;
            wallPIDValue = wallKp * wallError + wallKi * wallInt + wallKd * wallDeriv;
        } else {
             digitalWrite(LEDL, LOW); digitalWrite(LEDR, LOW);
        }

        encoderPID();

        const float encoderWeight = 0.4;
        const float wallWeight = 0.6;
        float totalCorrection = (encoderWeight * encoderPIDValue) + (wallWeight * wallPIDValue);

        int leftSpeed = constrain(dynamicSpeed + totalCorrection, -255, 255);
        int rightSpeed = constrain(dynamicSpeed - totalCorrection, -255, 255);
        setMotorSpeeds(leftSpeed, rightSpeed);
    }
     stopMotors();
     delay(50);
}

void moveForwardOneCellFast() {
    long targetTicks = CELL_DISTANCE_CM / CM_PER_TICK;
    noInterrupts();
    encoderCountLeft = 0;
    encoderCountRight = 0;
    interrupts();

    encoderInt = 0; encoderPrev = 0; wallInt = 0; wallPrev = 0;
    
    const int startSpeed = 180;
    const int endSpeed = 80;
    const float decelerationRate = 24.0;

    while (true) {
        long avgTicks = (encoderCountLeft + encoderCountRight) / 2;
        if (avgTicks >= targetTicks) break;

        float progress = avgTicks / (float)targetTicks;
        int dynamicSpeed = startSpeed - pow(progress, decelerationRate) * (startSpeed - endSpeed);
        dynamicSpeed = constrain(dynamicSpeed, endSpeed, startSpeed);

        readAllSensors();
        //if (frontVal < 8) break;

        wallPIDValue = 0;
        bool hasLeftWall = proxL > LEFT_WALL_THRESHOLD;
        bool hasRightWall = proxR > RIGHT_WALL_THRESHOLD;

        if (hasLeftWall && hasRightWall) {
            wallPID(proxL, proxR);
        } else if (hasRightWall) {
            wallError = RIGHT_WALL_TARGET - (float)proxR;
            wallInt += wallError; float wallDeriv = wallError - wallPrev; wallPrev = wallError;
            wallPIDValue = wallKp * wallError + wallKi * wallInt + wallKd * wallDeriv;
        } else if (hasLeftWall) {
            wallError = (float)proxL - LEFT_WALL_TARGET;
            wallInt += wallError; float wallDeriv = wallError - wallPrev; wallPrev = wallError;
            wallPIDValue = wallKp * wallError + wallKi * wallInt + wallKd * wallDeriv;
        }
        
        encoderPID();
        
        const float encoderWeight = 0.4;
        const float wallWeight = 0.6;
        float totalCorrection = (encoderWeight * encoderPIDValue) + (wallWeight * wallPIDValue);
        
        int leftSpeed = constrain(dynamicSpeed + totalCorrection, -255, 255);
        int rightSpeed = constrain(dynamicSpeed - totalCorrection, -255, 255);
        setMotorSpeeds(leftSpeed, rightSpeed);
    }
    // stopMotors();
    // delay(50);
}

void turn(float degrees, int speed) {
    float distance_per_wheel = (abs(degrees) / 360.0) * (PI * WHEEL_SEPARATION_CM);
    long targetTicks = distance_per_wheel / CM_PER_TICK;

    noInterrupts();
    encoderCountLeft = 0;
    encoderCountRight = 0;
    interrupts();
    
    if (degrees > 0) setMotorSpeeds(speed, -speed);

    else setMotorSpeeds(-speed, speed);

    while ((abs(encoderCountLeft) + abs(encoderCountRight)) / 2 < targetTicks) {
        delay(5);
    }
    stopMotors();
}

void executeMoveTo(int nx, int ny) {
    Heading targetHeading = robotHeading;
    if (nx > robotX) targetHeading = EAST;
    else if (nx < robotX) targetHeading = WEST;
    else if (ny > robotY) targetHeading = NORTH;
    else if (ny < robotY) targetHeading = SOUTH;

    int delta = (targetHeading - robotHeading + 4) % 4;
    if (delta == 1) { // Turn Right
        turn(TURN_DEGREES_90, TURN_SPEED);
        robotHeading = (Heading)((robotHeading + 1) % 4);
    } else if (delta == 2) { // Turn Around
        turn(TURN_DEGREES_180, TURN_SPEED);
         robotHeading = (Heading)((robotHeading + 2) % 4);
    } else if (delta == 3) { // Turn Left
        turn(-TURN_DEGREES_90, TURN_SPEED);
        robotHeading = (Heading)((robotHeading + 3) % 4);
    }
    
    moveForwardOneCell();

    robotX = nx;
    robotY = ny;
    visited[robotY][robotX] = true;
}

void executeMoveToFast(int nx, int ny) {
    Heading targetHeading = robotHeading;
    if (nx > robotX) targetHeading = EAST;
    else if (nx < robotX) targetHeading = WEST;
    else if (ny > robotY) targetHeading = NORTH;
    else if (ny < robotY) targetHeading = SOUTH;

    int delta = (targetHeading - robotHeading + 4) % 4;
    if (delta == 1) { // Turn Right
        turn(FAST_TURN_DEGREES_90, FAST_TURN_SPEED);
        robotHeading = (Heading)((robotHeading + 1) % 4);
    } else if (delta == 2) { // Turn Around
        turn(FAST_TURN_DEGREES_180, FAST_TURN_SPEED);
        // delay(100);
        // turn(FAST_TURN_DEGREES_90, FAST_TURN_SPEED);
        // robotHeading = (Heading)((robotHeading + 2) % 4);
    } else if (delta == 3) { // Left
        turn(-FAST_TURN_DEGREES_90, FAST_TURN_SPEED);
        robotHeading = (Heading)((robotHeading + 3) % 4);
    }
    
    moveForwardOneCellFast();

    robotX = nx;
    robotY = ny;
}

// =================================================================
// ================= ALGORITHM & UTILITY FUNCTIONS =================
// =================================================================

void IRAM_ATTR isrLeftEncoder() { encoderCountLeft++; }
void IRAM_ATTR isrRightEncoder() { encoderCountRight++; }
bool inBounds(int x, int y) { return x >= 0 && x < GRID_SIZE && y >= 0 && y < GRID_SIZE; }

void computeFloodfill(int gx, int gy) {
    for (int y = 0; y < GRID_SIZE; y++)
        for (int x = 0; x < GRID_SIZE; x++) distMap[y][x] = 10000;
    
    std::queue<Point> q;
    if (inBounds(gx, gy)) {
        distMap[gy][gx] = 0;
        q.push({gx, gy});
    }

    while (!q.empty()) {
        Point p = q.front(); q.pop();
        int d = distMap[p.y][p.x];
        if (!(wallsMap[p.y][p.x] & WALL_N) && inBounds(p.x, p.y + 1) && distMap[p.y + 1][p.x] > d + 1) { distMap[p.y + 1][p.x] = d + 1; q.push({p.x, p.y + 1}); }
        if (!(wallsMap[p.y][p.x] & WALL_E) && inBounds(p.x + 1, p.y) && distMap[p.y][p.x + 1] > d + 1) { distMap[p.y][p.x + 1] = d + 1; q.push({p.x + 1, p.y}); }
        if (!(wallsMap[p.y][p.x] & WALL_S) && inBounds(p.x, p.y - 1) && distMap[p.y - 1][p.x] > d + 1) { distMap[p.y - 1][p.x] = d + 1; q.push({p.x, p.y - 1}); }
        if (!(wallsMap[p.y][p.x] & WALL_W) && inBounds(p.x - 1, p.y) && distMap[p.y][p.x - 1] > d + 1) { distMap[p.y][p.x - 1] = d + 1; q.push({p.x - 1, p.y}); }
    }
}

bool nextCellTowardsGoal(int &nx, int &ny) {
    int cx = robotX;
    int cy = robotY;
    int currentDist = distMap[cy][cx];

    if (currentDist == 10000) return false; // Nowhere to go

    int dx[] = {0, 1, 0, -1}; // N, E, S, W
    int dy[] = {1, 0, -1, 0};
    uint8_t wallMasks[] = {WALL_N, WALL_E, WALL_S, WALL_W};

    int bestDist = currentDist;
    int bestDirection = -1; 

    // Check all 4 neighbors to find the one with the lowest distance
    for (int i = 0; i < 4; i++) {
        int nnx = cx + dx[i];
        int nny = cy + dy[i];

        if (inBounds(nnx, nny) && !(wallsMap[cy][cx] & wallMasks[i]) && distMap[nny][nnx] < bestDist) {
            bestDist = distMap[nny][nnx];
            bestDirection = i;
        }
    }

    if (bestDirection != -1) {
        nx = cx + dx[bestDirection];
        ny = cy + dy[bestDirection];
        return true;
    }

    return false; // No valid path forward was found
}

void pathReturnToStart() {
    Serial.print("Pathfinding to Start ("); Serial.print(START_X); Serial.print(", "); Serial.print(START_Y); Serial.println(")...");
    
    bool exploringOnReturn = true; // By default, continue exploring on the way back

    while (!(robotX == START_X && robotY == START_Y)) {
        if (exploringOnReturn) {
            senseWallsAtCurrentCell();
        }
        
        computeFloodfill(START_X, START_Y);

        int nx, ny;
        if (nextCellTowardsGoal(nx, ny)) {
            executeMoveTo(nx, ny);
        } else {
            if (exploringOnReturn) {
                Serial.println("Warning: Stuck on return path! Disabling exploration and using known map to find alternate route.");
                exploringOnReturn = false; // Switch to using known map only
            } else {
                Serial.print("Error: Still stuck even on known path! Aborting return journey.");
                currentState = AWAITING_FAST_RUN; // Give up and proceed to fast run state
                return;
            }
        }
    }
    
    Serial.println("Returned to start successfully!");

    Serial.println("Orienting to start heading...");
    int delta = (START_HEADING - robotHeading + 4) % 4;
    if (delta == 1) turn(TURN_DEGREES_90, TURN_SPEED);
    else if (delta == 2) { turn(TURN_DEGREES_90, TURN_SPEED); delay(100); turn(TURN_DEGREES_90, TURN_SPEED); }
    else if (delta == 3) turn(-TURN_DEGREES_90, TURN_SPEED);
    robotHeading = START_HEADING;
}


void runExploration() {
    senseWallsAtCurrentCell();
    computeFloodfill(goalCells[0].x, goalCells[0].y);

    bool isAtGoal = false;
    for (int i = 0; i < numGoalCells; i++) {
        if (robotX == goalCells[i].x && robotY == goalCells[i].y) {
            isAtGoal = true;
            break;
        }
    }

    if (isAtGoal) {
        stopMotors();
        Serial.println("Goal cell reached during exploration!");
        delay(1000);
        //pathReturnToStart();
        currentState = AWAITING_FAST_RUN;
        return;
    }

    int nx, ny;
    if (nextCellTowardsGoal(nx, ny)) {
        executeMoveTo(nx, ny);
    } else {
        Serial.println("Warning: Stuck! No optimal path to GOAL. Re-flooding and retrying...");
        computeFloodfill(goalCells[0].x, goalCells[0].y);
        if(nextCellTowardsGoal(nx,ny)){
            executeMoveTo(nx, ny);
        } else {
             Serial.println("Still stuck! Returning to START.");
             //pathReturnToStart();
             currentState = FINISHED;
        }
    }
}

void performFastRun() {
    robotX = START_X;
    robotY = START_Y;
    robotHeading = START_HEADING;

    Serial.println("Executing fastest path to goal...");
    computeFloodfill(goalCells[0].x, goalCells[0].y);

    while (!(robotX == goalCells[0].x && robotY == goalCells[0].y)) {
        int nx, ny;
        if (nextCellTowardsGoal(nx, ny)) {
            executeMoveToFast(nx, ny);
        } else {
            Serial.println("Error: Stuck during fast run!");
            break; 
        }
    }
    
    Serial.println("Fast run complete!");
}

//this is the current code and I have fixed the issues with the fast run can you just check my code and if you find something wrong in the code pls correct it




