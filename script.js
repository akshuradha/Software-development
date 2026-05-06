const canvas = document.getElementById('trafficCanvas');
const ctx = canvas.getContext('2d');

let isRunning = false;
let cars = [];
let signals = [];
let animationId;

const CAR_WIDTH = 25;
const CAR_HEIGHT = 15;
const SAFE_DISTANCE = 50;
const SIGNAL_CYCLE = 700;

let signalTimer = 0;
let emergencyOverride = false;

// ambulance frequency tuning
let emergencyCooldown = 0;
const EMERGENCY_COOLDOWN_TIME = 800;

/* ---------------- CANVAS ---------------- */
function resizeCanvas() {
    canvas.width = canvas.parentElement.clientWidth - 40;
    canvas.height = 600;
}
window.addEventListener('resize', resizeCanvas);
resizeCanvas();

/* ---------------- INITIALIZE NORMAL TRAFFIC ---------------- */
function initializeCars() {
    cars = [];

    // Horizontal traffic
    for (let i = 0; i < 8; i++) {
        cars.push({
            id: i,
            x: -i * 120,
            y: 270,
            direction: "right",
            speed: 1,
            state: "moving",
            isEmergency: false
        });
    }

    // Vertical traffic
    for (let i = 0; i < 8; i++) {
        cars.push({
            id: 100 + i,
            x: canvas.width / 2 - 20,
            y: -i * 150,
            direction: "down",
            speed: 1,
            state: "moving",
            isEmergency: false
        });
    }
}

/* ---------------- EMERGENCY INSIDE QUEUE ---------------- */
function spawnEmergencyVehicle() {
    const emergencyExists = cars.some(car => car.isEmergency);
    if (emergencyExists) return;

    const candidates = cars.filter(car =>
        !car.isEmergency &&
        (
            (car.direction === "right" && car.x < canvas.width / 2 - 150) ||
            (car.direction === "down" && car.y < 150)
        )
    );

    if (candidates.length === 0) return;

    const randomCar = candidates[Math.floor(Math.random() * candidates.length)];

    randomCar.isEmergency = true;
    randomCar.speed = 1.5;
}

/* ---------------- SIGNALS ---------------- */
function initializeSignals() {
    signals = [
        { x: canvas.width / 2 - 70, y: 230, state: "green" },
        { x: canvas.width / 2 + 70, y: 370, state: "red" },
        { x: canvas.width / 2 - 70, y: 180, state: "red" },
        { x: canvas.width / 2 + 70, y: 420, state: "green" }
    ];
}

/* ---------------- NORMAL SIGNAL CYCLE ---------------- */
function updateSignals() {
    if (emergencyOverride) return;

    signalTimer++;

    if (signalTimer > SIGNAL_CYCLE) {
        signalTimer = 0;

        if (signals[0].state === "green") {
            // vertical gets green
            signals[0].state = "red";
            signals[1].state = "green";
            signals[2].state = "green";
            signals[3].state = "red";
        } else {
            // horizontal gets green
            signals[0].state = "green";
            signals[1].state = "red";
            signals[2].state = "red";
            signals[3].state = "green";
        }
    }
}

/* ---------------- TEMPORARY EMERGENCY OVERRIDE ---------------- */
function emergencySignalOverride() {
    const emergencyCar = cars.find(car => car.isEmergency);

    if (!emergencyCar) {
        emergencyOverride = false;
        return;
    }

    emergencyOverride = true;

    if (emergencyCar.direction === "right") {
        signals[0].state = "green";
        signals[1].state = "red";
        signals[2].state = "red";
        signals[3].state = "green";
    }

    if (emergencyCar.direction === "down") {
        signals[0].state = "red";
        signals[1].state = "green";
        signals[2].state = "green";
        signals[3].state = "red";
    }
}

/* ---------------- DRAW INTERSECTION ---------------- */
function drawIntersection() {
    ctx.fillStyle = '#95a5a6';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    ctx.fillStyle = '#2c3e50';
    ctx.fillRect(0, 250, canvas.width, 100);
    ctx.fillRect(canvas.width / 2 - 50, 0, 100, canvas.height);

    ctx.strokeStyle = 'white';
    ctx.lineWidth = 2;
    ctx.setLineDash([20, 20]);

    ctx.beginPath();
    ctx.moveTo(0, 300);
    ctx.lineTo(canvas.width, 300);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(canvas.width / 2, 0);
    ctx.lineTo(canvas.width / 2, canvas.height);
    ctx.stroke();

    ctx.setLineDash([]);
}

/* ---------------- DRAW SIGNALS ---------------- */
function drawSignals() {
    signals.forEach(sig => {
        ctx.fillStyle = sig.state === "green" ? "#2ecc71" : "#e74c3c";

        ctx.beginPath();
        ctx.arc(sig.x, sig.y, 10, 0, Math.PI * 2);
        ctx.fill();
    });
}

/* ---------------- SAFE DISTANCE ---------------- */
function isTooClose(car) {
    for (let other of cars) {
        if (other.id !== car.id) {
            if (
                car.direction === "right" &&
                other.direction === "right" &&
                Math.abs(car.y - other.y) < 10
            ) {
                const dist = other.x - car.x;
                if (dist > 0 && dist < SAFE_DISTANCE) return true;
            }

            if (
                car.direction === "down" &&
                other.direction === "down" &&
                Math.abs(car.x - other.x) < 10
            ) {
                const dist = other.y - car.y;
                if (dist > 0 && dist < SAFE_DISTANCE) return true;
            }
        }
    }
    return false;
}

/* ---------------- UPDATE CARS ---------------- */
function updateCars() {
    cars.forEach(car => {
        let canMove = true;
        car.state = "moving";

        // horizontal stop line
        if (car.direction === "right") {
            const stopLine = canvas.width / 2 - 100;

            if (
                car.x + CAR_WIDTH >= stopLine &&
                car.x < stopLine + 30 &&
                signals[0].state === "red"
            ) {
                canMove = false;
                car.state = "stopped";
            }
        }

        // vertical stop line
        if (car.direction === "down") {
            const stopLine = 200;

            if (
                car.y + CAR_HEIGHT >= stopLine &&
                car.y < stopLine + 30 &&
                signals[2].state === "red"
            ) {
                canMove = false;
                car.state = "stopped";
            }
        }

        // safe distance
        if (isTooClose(car)) {
            canMove = false;
            car.state = "unsafe";
        }

        // move
        if (canMove) {
            if (car.direction === "right") {
                car.x += car.speed;
            }

            if (car.direction === "down") {
                car.y += car.speed;
            }
        }
    });

    // remove cars leaving screen
    cars = cars.filter(car => {
        if (car.direction === "right" && car.x > canvas.width) return false;
        if (car.direction === "down" && car.y > canvas.height) return false;
        return true;
    });

    // replenish horizontal traffic
    while (cars.filter(c => c.direction === "right").length < 8) {
        cars.push({
            id: Date.now() + Math.random(),
            x: -CAR_WIDTH,
            y: 270,
            direction: "right",
            speed: 1,
            state: "moving",
            isEmergency: false
        });
    }

    // replenish vertical traffic
    while (cars.filter(c => c.direction === "down").length < 8) {
        cars.push({
            id: Date.now() + Math.random(),
            x: canvas.width / 2 - 20,
            y: -CAR_HEIGHT,
            direction: "down",
            speed: 1,
            state: "moving",
            isEmergency: false
        });
    }
}

/* ---------------- DRAW CARS ---------------- */
function drawCars() {
    cars.forEach(car => {
        ctx.fillStyle = car.isEmergency ? 'yellow' : '#3498db';
        ctx.fillRect(car.x, car.y, CAR_WIDTH, CAR_HEIGHT);

        // siren for ambulance
        if (car.isEmergency) {
            ctx.fillStyle = 'red';
            ctx.beginPath();
            ctx.arc(car.x + 5, car.y - 5, 4, 0, Math.PI * 2);
            ctx.fill();

            ctx.fillStyle = 'blue';
            ctx.beginPath();
            ctx.arc(car.x + 15, car.y - 5, 4, 0, Math.PI * 2);
            ctx.fill();
        }

        // border state
        if (car.state === "moving") {
            ctx.strokeStyle = "lime";
        } else if (car.state === "stopped") {
            ctx.strokeStyle = "red";
        } else if (car.state === "unsafe") {
            ctx.strokeStyle = "purple";
        }

        ctx.lineWidth = 2;
        ctx.strokeRect(car.x - 2, car.y - 2, CAR_WIDTH + 4, CAR_HEIGHT + 4);
    });
}

/* ---------------- DASHBOARD ---------------- */
function updateDashboard() {
    document.getElementById('totalVehicles').innerText = cars.length;

    // ignore ambulance in congestion to avoid blur/spikes
    const normalCars = cars.filter(c => !c.isEmergency);

    const unsafe = normalCars.filter(c => c.state === "unsafe").length;

    const congestion = normalCars.length > 0
        ? Math.floor((unsafe / normalCars.length) * 100)
        : 0;

    document.getElementById('congestionFill').style.width = `${congestion}%`;
    document.getElementById('congestionValue').innerText = `${congestion}%`;

    const stopped = normalCars.filter(c => c.state !== "moving").length;
    document.getElementById('queueLength').innerText = stopped;
}

/* ---------------- ANIMATION ---------------- */
function animate() {
    if (!isRunning) return;

    ctx.clearRect(0, 0, canvas.width, canvas.height);

    drawIntersection();

    // normal cycle
    updateSignals();

    // ambulance appears multiple times during demo
    if (emergencyCooldown > 0) {
        emergencyCooldown--;
    } else {
        const emergencyExists = cars.some(car => car.isEmergency);

        if (!emergencyExists && Math.random() < 0.002) {
            spawnEmergencyVehicle();
            emergencyCooldown = EMERGENCY_COOLDOWN_TIME;
        }
    }

    // temporary ambulance priority
    emergencySignalOverride();

    drawSignals();

    updateCars();
    drawCars();

    updateDashboard();

    animationId = requestAnimationFrame(animate);
}

/* ---------------- BUTTONS ---------------- */
document.getElementById('startBtn').addEventListener('click', () => {
    if (!isRunning) {
        isRunning = true;
        animate();
    }
});

document.getElementById('pauseBtn').addEventListener('click', () => {
    isRunning = false;
    cancelAnimationFrame(animationId);
});

document.getElementById('resetBtn').addEventListener('click', () => {
    isRunning = false;
    cancelAnimationFrame(animationId);

    signalTimer = 0;
    emergencyOverride = false;
    emergencyCooldown = 0;

    initializeCars();
    initializeSignals();

    drawIntersection();
    drawSignals();
    drawCars();
    updateDashboard();
});

/* ---------------- INIT ---------------- */
initializeCars();
initializeSignals();
drawIntersection();
drawSignals();
drawCars();
updateDashboard();