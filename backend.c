/*
 * Dynamic Traffic Flow and Congestion Simulation System
 *
 * Features:
 *   Discrete time-step simulation
 *   FIFO vehicle queues per road
 *   Traffic signal rotation with emergency override
 *   Safe distance enforcement and spillback detection
 *   Emergency vehicle priority handling
 *   Per road congestion tracking
 *   JSON output at every time step to data.json
 *   Final console report with full metrics
 */

 #include <stdio.h>
 #include <stdlib.h>
 #include <string.h>
 #include <time.h>
 #include <math.h>
 
 /* ============================================================
  *  CONSTANTS
  */
 #define MAX_ROADS           8
 #define MAX_INTERSECTIONS   4
 #define MAX_VEHICLES        500
 #define QUEUE_CAPACITY      100
 #define SAFE_DISTANCE       10      /* minimum position gap between vehicles */
 #define SIM_DURATION        60      /* total time steps                      */
 #define JSON_FILE           "data.json"
 
 /* Vehicle types */
 typedef enum { NORMAL = 0, EMERGENCY = 1 } VehicleType;
 
 /* Signal states */
 typedef enum { RED = 0, GREEN = 1, YELLOW = 2 } SignalState;
 
 /* ============================================================
  *  DATA STRUCTURES
  */
 
 /* ---------- Vehicle ---------- */
 typedef struct {
     int          id;
     int          entry_time;       /* time step when vehicle entered system  */
     int          source_road;
     int          destination_road;
     int          max_speed;        /* units per time step                    */
     int          current_speed;
     VehicleType  type;
     int          waiting_time;     /* steps spent waiting (speed == 0)       */
     int          position;         /* 0 = entry, road->length = exit         */
     int          current_road;     /* road the vehicle is currently on       */
     int          active;           /* 1 = in simulation, 0 = completed/free  */
     int          exit_time;        /* time step when vehicle left the road   */
 } Vehicle;
 
 /* ---------- FIFO Queue of vehicle IDs ---------- */
 typedef struct {
     int data[QUEUE_CAPACITY];
     int head;
     int tail;
     int count;
 } Queue;
 
 /* ---------- Road ---------- */
 typedef struct {
     int   id;
     int   capacity;            /* max vehicles allowed on road              */
     int   max_speed;           /* speed limit                               */
     int   congestion_threshold;/* vehicle count at which congestion begins  */
     int   length;              /* road length in position units             */
     int   current_vehicle_count;
     int   connected_intersection_in;  /* intersection at entry (-1 if none) */
     int   connected_intersection_out; /* intersection at exit  (-1 if none) */
 
     /* per-road metrics */
     int   max_queue_observed;
     float congestion_level;    /* 0.0 to 1.0                                */
     int   total_passed;        /* vehicles that fully traversed this road   */
 
     Queue vehicle_queue;       /* ordered list of vehicle IDs on this road  */
 } Road;
 
 /* ---------- Intersection ---------- */
 typedef struct {
     int   id;
     int   incoming_roads[MAX_ROADS];
     int   num_incoming;
     int   outgoing_roads[MAX_ROADS];
     int   num_outgoing;
     int   signal_cycle_duration;   /* steps per green phase                */
     int   current_signal_index;    /* which incoming road is green now     */
     int   timer;                   /* counts up to cycle_duration          */
     int   emergency_override;      /* >0 = override active for N steps     */
     int   emergency_road;          /* which road gets green during override*/
 } Intersection;
 
 /* ---------- Global Metrics ---------- */
 typedef struct {
     int   total_vehicles_completed;
     float avg_waiting_time;
     int   max_queue_length;
     float congestion_per_road[MAX_ROADS];
     int   emergency_vehicles_handled;
     float avg_emergency_response_time;
     int   total_emergency_response_sum;
 } Metrics;
 
 /* ============================================================
  *  GLOBALS
  */
 static Road          roads[MAX_ROADS];
 static Intersection  intersections[MAX_INTERSECTIONS];
 static Vehicle       vehicles[MAX_VEHICLES];
 static Metrics       metrics;
 static int           num_roads        = MAX_ROADS;
 static int           num_intersections= MAX_INTERSECTIONS;
 static int           next_vehicle_id  = 1;
 static int           current_time     = 0;
 static int           total_waiting_sum= 0;
 
 /* ============================================================
  *  QUEUE HELPERS
  */
 static void queue_init(Queue *q) {
     q->head  = 0;
     q->tail  = 0;
     q->count = 0;
     memset(q->data, -1, sizeof(q->data));
 }
 
 static int queue_push(Queue *q, int vid) {
     if (q->count >= QUEUE_CAPACITY) return 0; /* full */
     q->data[q->tail] = vid;
     q->tail = (q->tail + 1) % QUEUE_CAPACITY;
     q->count++;
     return 1;
 }
 
 static int queue_pop(Queue *q) {
     if (q->count == 0) return -1;
     int vid = q->data[q->head];
     q->head = (q->head + 1) % QUEUE_CAPACITY;
     q->count--;
     return vid;
 }
 
 static int queue_peek(const Queue *q) {
     if (q->count == 0) return -1;
     return q->data[q->head];
 }
 
 /* Remove a specific vehicle ID from the queue (for emergency re-ordering) */
 static void queue_remove(Queue *q, int vid) {
     Queue tmp;
     queue_init(&tmp);
     for (int i = 0; i < q->count; i++) {
         int v = q->data[(q->head + i) % QUEUE_CAPACITY];
         if (v != vid) queue_push(&tmp, v);
     }
     *q = tmp;
 }
 
 /* Insert a vehicle at the FRONT of the queue */
 static void queue_push_front(Queue *q, int vid) {
     if (q->count >= QUEUE_CAPACITY) return;
     q->head = (q->head - 1 + QUEUE_CAPACITY) % QUEUE_CAPACITY;
     q->data[q->head] = vid;
     q->count++;
 }
 
 /* ============================================================
  *  INIT
  */
 void initializeSimulation(void) {
     srand(42); /* deterministic seed for reproducibility */
 
     /* ------ Roads ------ */
     /*
      * Linear pipeline layout (8 roads, 4 intersections):
      *
      *  [R0]-->[I0]-->[R1]-->[I1]-->[R2]-->[I2]-->[R3]  (main corridor)
      *               |               |
      *              [R4]            [R5]
      *               |               |
      *  [R6]-->[I3]--+               +-->[R7] (side branches terminate)
      *
      * Entry roads  : R0, R6
      * Exit  roads  : R3, R7 (no outgoing intersection)
      * Vehicles travel: R0 -> I0 -> R1 -> I1 -> R2 -> I2 -> R3 (destination)
      *              or: R0 -> I0 -> R4 -> I3 -> R1 -> I1 -> ...
      *              or: R6 -> I3 -> R1 -> I1 -> R2 -> I2 -> R3
      *              or: R6 -> I3 -> R4 (short route)
      */
     int caps[]      = {20, 18, 16, 14,  10, 12, 20, 12};
     int speeds[]    = {60, 55, 50, 45,  40, 40, 60, 40};
     int thresholds[]= {12, 11, 10,  9,   7,  8, 12,  8};
     int lengths[]   = { 80, 70, 70, 60,  50, 50, 80, 50};
     /* connected_intersection_in: which intersection feeds INTO this road */
     int inter_in[]  = {-1,  0,  1,  2,   0,  1,  -1,  2};
     /* connected_intersection_out: which intersection this road feeds INTO */
     int inter_out[] = { 0,  1,  2, -1,   3,  -1,  3, -1};
 
     for (int i = 0; i < num_roads; i++) {
         roads[i].id                      = i;
         roads[i].capacity                = caps[i];
         roads[i].max_speed               = speeds[i];
         roads[i].congestion_threshold    = thresholds[i];
         roads[i].length                  = lengths[i];
         roads[i].current_vehicle_count   = 0;
         roads[i].connected_intersection_in  = inter_in[i];
         roads[i].connected_intersection_out = inter_out[i];
         roads[i].max_queue_observed      = 0;
         roads[i].congestion_level        = 0.0f;
         roads[i].total_passed            = 0;
         queue_init(&roads[i].vehicle_queue);
     }
 
     /* ------ Intersections ------ */
     /* I0: R0 arrives -> outgoing R1 and R4 */
     intersections[0].id = 0;
     intersections[0].incoming_roads[0] = 0;
     intersections[0].num_incoming = 1;
     intersections[0].outgoing_roads[0] = 1;
     intersections[0].outgoing_roads[1] = 4;
     intersections[0].num_outgoing = 2;
     intersections[0].signal_cycle_duration = 5;
     intersections[0].current_signal_index  = 0;
     intersections[0].timer                 = 0;
     intersections[0].emergency_override    = 0;
     intersections[0].emergency_road        = -1;
 
     /* I1: R1 and R5 arrive -> outgoing R2 and R5-exit */
     intersections[1].id = 1;
     intersections[1].incoming_roads[0] = 1;
     intersections[1].incoming_roads[1] = 4; /* R4 also merges here via I3 */
     intersections[1].num_incoming = 2;
     intersections[1].outgoing_roads[0] = 2;
     intersections[1].outgoing_roads[1] = 5;
     intersections[1].num_outgoing = 2;
     intersections[1].signal_cycle_duration = 6;
     intersections[1].current_signal_index  = 0;
     intersections[1].timer                 = 0;
     intersections[1].emergency_override    = 0;
     intersections[1].emergency_road        = -1;
 
     /* I2: R2 arrives -> outgoing R3 and R7 */
     intersections[2].id = 2;
     intersections[2].incoming_roads[0] = 2;
     intersections[2].num_incoming = 1;
     intersections[2].outgoing_roads[0] = 3;
     intersections[2].outgoing_roads[1] = 7;
     intersections[2].num_outgoing = 2;
     intersections[2].signal_cycle_duration = 4;
     intersections[2].current_signal_index  = 0;
     intersections[2].timer                 = 0;
     intersections[2].emergency_override    = 0;
     intersections[2].emergency_road        = -1;
 
     /* I3: R6 and R4 arrive -> outgoing R1 */
     intersections[3].id = 3;
     intersections[3].incoming_roads[0] = 6;
     intersections[3].incoming_roads[1] = 4;
     intersections[3].num_incoming = 2;
     intersections[3].outgoing_roads[0] = 1;
     intersections[3].num_outgoing = 1;
     intersections[3].signal_cycle_duration = 5;
     intersections[3].current_signal_index  = 0;
     intersections[3].timer                 = 0;
     intersections[3].emergency_override    = 0;
     intersections[3].emergency_road        = -1;
 
     /* ------ Vehicles array ------ */
     memset(vehicles, 0, sizeof(vehicles));
 
     /* ------ Metrics ------ */
     memset(&metrics, 0, sizeof(metrics));
 
     printf("[INIT] Simulation initialised: %d roads, %d intersections, "
            "duration=%d steps\n", num_roads, num_intersections, SIM_DURATION);
 }
 
 /* ============================================================
  *  SIGNAL LOGIC
  */
 void updateSignals(void) {
     for (int i = 0; i < num_intersections; i++) {
         Intersection *inter = &intersections[i];
 
         /* Handle emergency override countdown */
         if (inter->emergency_override > 0) {
             inter->emergency_override--;
             printf("[SIGNAL] Intersection %d: EMERGENCY override active "
                    "(%d steps left), road %d GREEN\n",
                    i, inter->emergency_override, inter->emergency_road);
             continue;
         }
 
         inter->timer++;
         if (inter->timer >= inter->signal_cycle_duration) {
             inter->timer = 0;
             inter->current_signal_index =
                 (inter->current_signal_index + 1) % inter->num_incoming;
             printf("[SIGNAL] Intersection %d: rotated to road %d GREEN\n",
                    i, inter->incoming_roads[inter->current_signal_index]);
         }
     }
 }
 
 /* Helper: is road `rid` currently green at its exit intersection? */
 static int road_has_green(int rid) {
     int iid = roads[rid].connected_intersection_out;
     if (iid < 0 || iid >= num_intersections) return 1; /* no intersection = always go */
 
     Intersection *inter = &intersections[iid];
 
     /* Emergency override */
     if (inter->emergency_override > 0) {
         return (inter->emergency_road == rid);
     }
 
     /* Normal: green if current index points to this road */
     return (inter->incoming_roads[inter->current_signal_index] == rid);
 }
 
 /* ============================================================
  *  ADD VEHICLES
  */
 void addVehicles(void) {
     /* Deterministic arrival schedule: ~2-4 vehicles per step */
     int arrivals = 2 + (current_time % 3); /* 2 or 3 or 4 */
 
     /* Occasionally (every 10 steps) add an emergency vehicle */
     int add_emergency = (current_time > 0 && current_time % 10 == 0);
 
     for (int a = 0; a < arrivals + add_emergency; a++) {
         if (next_vehicle_id >= MAX_VEHICLES) break;
 
         /* Pick a source road that has an entry (no incoming intersection) */
         int src_candidates[] = {0, 0, 6};   /* R0 (main), R0, R6 (side) */
         int src = src_candidates[a % 3];
         if (roads[src].current_vehicle_count >= roads[src].capacity) continue;
 
         /* Destination: exit roads (no outgoing intersection) */
         int dst_candidates[] = {3, 7, 3};   /* R3 (main exit), R7 (branch exit) */
         int dst = dst_candidates[a % 3];
 
         Vehicle *v = &vehicles[next_vehicle_id - 1];
         v->id              = next_vehicle_id++;
         v->entry_time      = current_time;
         v->source_road     = src;
         v->destination_road= dst;
         v->max_speed       = roads[src].max_speed;
         v->current_speed   = v->max_speed;
         v->waiting_time    = 0;
         v->position        = 0;
         v->current_road    = src;
         v->active          = 1;
         v->exit_time       = -1;
         v->type            = (a == arrivals) ? EMERGENCY : NORMAL;
 
         queue_push(&roads[src].vehicle_queue, v->id);
         roads[src].current_vehicle_count++;
 
         printf("[ADD] Vehicle %d (%s) added to road %d -> dest road %d\n",
                v->id,
                v->type == EMERGENCY ? "EMERGENCY" : "normal",
                src, dst);
     }
 }
 
 /* ============================================================
  *  MOVE VEHICLES
  */
 void moveVehicles(void) {
     for (int rid = 0; rid < num_roads; rid++) {
         Road  *road = &roads[rid];
         Queue *q    = &road->vehicle_queue;
 
         if (q->count == 0) continue;
 
         /* Only the front vehicle can potentially exit the road */
         int has_green = road_has_green(rid);
 
         /* Iterate through all vehicles on the road in order */
         for (int qi = 0; qi < q->count; qi++) {
             int vid = q->data[(q->head + qi) % QUEUE_CAPACITY];
             if (vid < 1 || vid > MAX_VEHICLES) continue;
             Vehicle *v = &vehicles[vid - 1];
             if (!v->active) continue;
 
             /* Determine effective speed */
             int spd = v->current_speed;
 
             /* Front vehicle: check signal */
             if (qi == 0 && !has_green) {
                 spd = 0; /* red light - stop */
             }
 
             /* Non-front vehicles: can only move up to position of vehicle ahead */
             if (qi > 0) {
                 int front_vid = q->data[(q->head + qi - 1) % QUEUE_CAPACITY];
                 Vehicle *front = &vehicles[front_vid - 1];
                 int gap = front->position - v->position;
                 if (gap <= SAFE_DISTANCE) spd = 0; /* too close */
                 else if (spd > gap - SAFE_DISTANCE) spd = gap - SAFE_DISTANCE;
             }
 
             if (spd == 0) {
                 v->waiting_time++;
                 v->current_speed = 0;
                 continue;
             }
 
             v->position     += spd;
             v->current_speed = spd;
 
             /* Check if vehicle has reached road end */
             if (v->position >= road->length) {
                 /* Has it reached its final destination? */
                 if (rid == v->destination_road) {
                     v->active    = 0;
                     v->exit_time = current_time;
                     queue_remove(q, vid);
                     road->current_vehicle_count--;
                     road->total_passed++;
                     metrics.total_vehicles_completed++;
                     total_waiting_sum += v->waiting_time;
 
                     printf("[MOVE] Vehicle %d COMPLETED trip on road %d "
                            "(wait=%d)\n", vid, rid, v->waiting_time);
                 } else {
                     /* Move to next road (first outgoing from exit intersection) */
                     int iid = road->connected_intersection_out;
                     if (iid >= 0 && iid < num_intersections) {
                         Intersection *inter = &intersections[iid];
                         if (inter->num_outgoing > 0) {
                             int next_rid = inter->outgoing_roads[0];
                             /* Pick outgoing road closest to destination:
                              * prefer destination itself, else pick road
                              * with higher id as a simple heuristic       */
                             for (int oi = 0; oi < inter->num_outgoing; oi++) {
                                 int or2 = inter->outgoing_roads[oi];
                                 if (or2 == v->destination_road) {
                                     next_rid = or2; break;
                                 }
                                 /* Prefer roads leading toward destination
                                  * (higher road id = further downstream)  */
                                 if (or2 > next_rid &&
                                     or2 != v->current_road)
                                     next_rid = or2;
                             }
                             if (roads[next_rid].current_vehicle_count
                                 < roads[next_rid].capacity) {
                                 queue_remove(q, vid);
                                 road->current_vehicle_count--;
                                 v->position = 0;
                                 v->current_speed = roads[next_rid].max_speed;
                                 v->current_road  = next_rid;
                                 queue_push(&roads[next_rid].vehicle_queue, vid);
                                 roads[next_rid].current_vehicle_count++;
                                 printf("[MOVE] Vehicle %d transferred: "
                                        "road %d -> road %d\n",
                                        vid, rid, next_rid);
                             }
                             /* else: spillback handled in detectSpillback */
                         }
                     } else {
                         /* No intersection - road ends here, vehicle done */
                         v->active    = 0;
                         v->exit_time = current_time;
                         queue_remove(q, vid);
                         road->current_vehicle_count--;
                         road->total_passed++;
                         metrics.total_vehicles_completed++;
                         total_waiting_sum += v->waiting_time;
                         printf("[MOVE] Vehicle %d exited network from road %d\n",
                                vid, rid);
                     }
                 }
                 qi--; /* re-check same index after removal */
             }
         }
     }
 }
 
 /* ============================================================
  *  ENFORCE SAFE DISTANCE
  */
 void enforceSafeDistance(void) {
     for (int rid = 0; rid < num_roads; rid++) {
         Queue *q = &roads[rid].vehicle_queue;
         if (q->count < 2) continue;
 
         for (int qi = 1; qi < q->count; qi++) {
             int vid       = q->data[(q->head + qi)     % QUEUE_CAPACITY];
             int front_vid = q->data[(q->head + qi - 1) % QUEUE_CAPACITY];
 
             Vehicle *v     = &vehicles[vid - 1];
             Vehicle *front = &vehicles[front_vid - 1];
 
             if (!v->active || !front->active) continue;
 
             int gap = front->position - v->position;
             if (gap < SAFE_DISTANCE && gap >= 0) {
                 /* Push vehicle back to maintain safe distance */
                 int new_pos = front->position - SAFE_DISTANCE;
                 if (new_pos < 0) new_pos = 0;
                 /* Only adjust if vehicle is ahead of the clamped position */
                 if (v->position > new_pos) {
                     printf("[SAFE] Vehicle %d position adjusted %d->%d "
                            "(behind vehicle %d)\n",
                            vid, v->position, new_pos, front_vid);
                     v->position = new_pos;
                 }
                 v->current_speed = 0;
                 v->waiting_time++;
             } else if (gap < 0) {
                 /* Overlap - hard clamp */
                 v->position = (front->position - SAFE_DISTANCE > 0)
                               ? front->position - SAFE_DISTANCE : 0;
                 v->current_speed = 0;
                 v->waiting_time++;
             }
         }
     }
 }
 
 /* ============================================================
  *  HANDLE EMERGENCY
  */
 void handleEmergency(void) {
     for (int rid = 0; rid < num_roads; rid++) {
         Queue *q = &roads[rid].vehicle_queue;
         if (q->count == 0) continue;
 
         /* Scan for emergency vehicles not at the front */
         for (int qi = 1; qi < q->count; qi++) {
             int vid = q->data[(q->head + qi) % QUEUE_CAPACITY];
             Vehicle *v = &vehicles[vid - 1];
             if (!v->active || v->type != EMERGENCY) continue;
 
             printf("[EMERG] Vehicle %d (EMERGENCY) promoted to front of "
                    "road %d queue\n", vid, rid);
 
             /* Promote to front */
             queue_remove(q, vid);
             queue_push_front(q, vid);
 
             /* Override signal at exit intersection */
             int iid = roads[rid].connected_intersection_out;
             if (iid >= 0 && iid < num_intersections) {
                 intersections[iid].emergency_override = 3; /* 3 steps */
                 intersections[iid].emergency_road     = rid;
                 printf("[EMERG] Signal override at intersection %d "
                        "for road %d (3 steps)\n", iid, rid);
             }
 
             /* Track response time */
             int response = current_time - v->entry_time;
             metrics.total_emergency_response_sum += response;
             metrics.emergency_vehicles_handled++;
             break; /* one emergency per road per step */
         }
     }
 }
 
 /* ============================================================
  *  DETECT SPILLBACK
  */
 void detectSpillback(void) {
     for (int rid = 0; rid < num_roads; rid++) {
         Road *road = &roads[rid];
         if (road->current_vehicle_count >= road->capacity) {
             printf("[SPILL] Road %d is FULL (%d/%d) - spillback blocking "
                    "upstream transfers\n",
                    rid, road->current_vehicle_count, road->capacity);
 
             /* Notify the road feeding into this road to stop front vehicle */
             int iid = road->connected_intersection_in;
             if (iid >= 0 && iid < num_intersections) {
                 Intersection *inter = &intersections[iid];
                 /* Force red on all incoming roads to this full road */
                 for (int ii = 0; ii < inter->num_incoming; ii++) {
                     int upstream_rid = inter->incoming_roads[ii];
                     Queue *uq = &roads[upstream_rid].vehicle_queue;
                     if (uq->count > 0) {
                         int front_vid = queue_peek(uq);
                         Vehicle *fv = &vehicles[front_vid - 1];
                         if (fv->active) {
                             fv->current_speed = 0;
                             fv->waiting_time++;
                         }
                     }
                 }
             }
         }
     }
 }
 
 /* ============================================================
  *  UPDATE CONGESTION
  */
 void updateCongestion(void) {
     for (int rid = 0; rid < num_roads; rid++) {
         Road *road = &roads[rid];
         int   count = road->current_vehicle_count;
 
         /* Update congestion level (0.0 - 1.0) */
         road->congestion_level = (float)count / (float)road->capacity;
         metrics.congestion_per_road[rid] = road->congestion_level;
 
         /* If congested: reduce speed of all vehicles on road */
         if (count > road->congestion_threshold) {
             float factor = 1.0f - (road->congestion_level * 0.5f);
             Queue *q = &road->vehicle_queue;
             for (int qi = 0; qi < q->count; qi++) {
                 int vid = q->data[(q->head + qi) % QUEUE_CAPACITY];
                 Vehicle *v = &vehicles[vid - 1];
                 if (!v->active) continue;
                 int new_spd = (int)(road->max_speed * factor);
                 if (new_spd < 1) new_spd = 1;
                 if (v->current_speed > new_spd) v->current_speed = new_spd;
                 v->waiting_time++; /* congestion adds effective wait */
             }
             printf("[CONG] Road %d CONGESTED: %d/%d vehicles, "
                    "level=%.2f, speed capped at factor %.2f\n",
                    rid, count, road->capacity,
                    road->congestion_level, factor);
         }
 
         /* Track max queue length */
         if (count > road->max_queue_observed) {
             road->max_queue_observed = count;
         }
         if (count > metrics.max_queue_length) {
             metrics.max_queue_length = count;
         }
     }
 }
 
 /* ============================================================
  *  RECORD METRICS
  */
 void recordMetrics(void) {
     /* avg waiting time */
     if (metrics.total_vehicles_completed > 0) {
         metrics.avg_waiting_time =
             (float)total_waiting_sum / metrics.total_vehicles_completed;
     }
 
     /* avg emergency response time */
     if (metrics.emergency_vehicles_handled > 0) {
         metrics.avg_emergency_response_time =
             (float)metrics.total_emergency_response_sum /
             metrics.emergency_vehicles_handled;
     }
 }
 
 /* ============================================================
  *  JSON OUTPUT
  *  Writes the snapshot for the current time step into the file.
  *  On time step 1  : opens the file fresh and writes the opening bracket.
  *  On every step   : appends one snapshot object.
  *  After last step : the caller closes the array and the file.
  */
 static FILE *json_fp = NULL;   /* kept open across all time steps */
 
 static void openJSON(void) {
     json_fp = fopen(JSON_FILE, "w");
     if (!json_fp) { perror("fopen data.json"); return; }
     /* Start the top-level array that will hold one object per time step */
     fprintf(json_fp, "[\n");
 }
 
 static void writeJSON(void) {
     if (!json_fp) return;
 
     /* Separate objects with a comma, but not before the very first one */
     if (current_time > 1) {
         fprintf(json_fp, ",\n");
     }
 
     fprintf(json_fp, "  {\n");
     fprintf(json_fp, "    \"time\": %d,\n", current_time);
 
     /* --- vehicles active this step --- */
     fprintf(json_fp, "    \"vehicles\": [\n");
     int first = 1;
     for (int i = 0; i < next_vehicle_id - 1; i++) {
         Vehicle *v = &vehicles[i];
         if (!v->active) continue;
         if (!first) fprintf(json_fp, ",\n");
         fprintf(json_fp,
             "      { \"id\": %d, \"road\": %d, \"position\": %d,"
             " \"speed\": %d, \"waiting\": %d, \"type\": \"%s\" }",
             v->id, v->current_road, v->position,
             v->current_speed, v->waiting_time,
             v->type == EMERGENCY ? "emergency" : "normal");
         first = 0;
     }
     fprintf(json_fp, "\n    ],\n");
 
     /* --- signal states --- */
     fprintf(json_fp, "    \"signals\": [\n");
     int sfirst = 1;
     for (int i = 0; i < num_intersections; i++) {
         Intersection *inter = &intersections[i];
         for (int ii = 0; ii < inter->num_incoming; ii++) {
             int rid = inter->incoming_roads[ii];
             const char *state;
             if (inter->emergency_override > 0) {
                 state = (inter->emergency_road == rid) ? "GREEN" : "RED";
             } else {
                 state = (inter->current_signal_index == ii) ? "GREEN" : "RED";
             }
             if (!sfirst) fprintf(json_fp, ",\n");
             fprintf(json_fp,
                 "      { \"intersection\": %d, \"road\": %d, \"state\": \"%s\" }",
                 i, rid, state);
             sfirst = 0;
         }
     }
     fprintf(json_fp, "\n    ],\n");
 
     /* --- road stats --- */
     fprintf(json_fp, "    \"roads\": [\n");
     for (int i = 0; i < num_roads; i++) {
         if (i > 0) fprintf(json_fp, ",\n");
         fprintf(json_fp,
             "      { \"id\": %d, \"vehicle_count\": %d,"
             " \"capacity\": %d, \"congestion_level\": %.2f,"
             " \"max_speed\": %d }",
             i, roads[i].current_vehicle_count,
             roads[i].capacity, roads[i].congestion_level,
             roads[i].max_speed);
     }
     fprintf(json_fp, "\n    ],\n");
 
     /* --- metrics snapshot --- */
     fprintf(json_fp,
         "    \"metrics\": {\n"
         "      \"completed\": %d,\n"
         "      \"avg_waiting_time\": %.2f,\n"
         "      \"max_queue_length\": %d,\n"
         "      \"emergency_handled\": %d\n"
         "    }\n",
         metrics.total_vehicles_completed,
         metrics.avg_waiting_time,
         metrics.max_queue_length,
         metrics.emergency_vehicles_handled);
 
     fprintf(json_fp, "  }");   /* no newline: comma or closing bracket comes next */
     fflush(json_fp);           /* flush after every step so file is always readable */
 }
 
 static void closeJSON(void) {
     if (!json_fp) return;
     fprintf(json_fp, "\n]\n");  /* close the top-level array */
     fclose(json_fp);
     json_fp = NULL;
 }
 
 /* ============================================================
  *  GENERATE FINAL REPORT
  */
 void generateReport(void) {
     printf("\n");
     printf("TRAFFIC SIMULATION FINAL REPORT\n");
     printf("Simulation duration  : %d time steps\n", SIM_DURATION);
     printf("Total vehicles added : %d\n", next_vehicle_id - 1);
     printf("Vehicles completed   : %d\n", metrics.total_vehicles_completed);
     printf("Avg waiting time     : %.2f steps\n", metrics.avg_waiting_time);
     printf("Max queue length     : %d vehicles\n", metrics.max_queue_length);
     printf("Emergency handled    : %d\n", metrics.emergency_vehicles_handled);
     printf("Avg emergency resp   : %.2f steps\n", metrics.avg_emergency_response_time);
     printf("Per road congestion levels\n");
     for (int i = 0; i < num_roads; i++) {
         printf("  Road %d  congestion %.2f  max queue %d  passed %d\n",
                i,
                roads[i].congestion_level,
                roads[i].max_queue_observed,
                roads[i].total_passed);
     }
     printf("End of report\n");
 }
 
 /* ============================================================
  *  MAIN LOOP
  */
 int main(void) {
     initializeSimulation();
 
     /* Open data.json once and write the opening bracket */
     openJSON();
 
     for (current_time = 1; current_time <= SIM_DURATION; current_time++) {
         printf("\nTIME STEP %d of %d\n", current_time, SIM_DURATION);
 
         updateSignals();
         addVehicles();
         moveVehicles();
         enforceSafeDistance();
         handleEmergency();
         detectSpillback();
         updateCongestion();
         recordMetrics();
         writeJSON();   /* appends this step's snapshot to the open file */
 
         printf("[STEP %d] Active %d  Completed %d  Max queue %d\n",
                current_time,
                next_vehicle_id - 1 - metrics.total_vehicles_completed,
                metrics.total_vehicles_completed,
                metrics.max_queue_length);
     }
 
     /* Close the JSON array and the file */
     closeJSON();
 
     generateReport();
     printf("\nSimulation complete. All %d time steps written to %s\n",
            SIM_DURATION, JSON_FILE);
     return 0;
 }