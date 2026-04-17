/* Name: Matthew Palmer
 * Date: 4/17/2026
 * Desc: Traffic Control/Stop Sign Intersection Simulator
 *
 * Intersection layout (4 quadrants):
 *        N(^)
 *    NW  |  NE
 * W(>)---+---E(<)
 *    SW  |  SE
 *        S(v)
 *
 * Quadrant usage per maneuver (right turns uses NO quadrants):
 *   From ^ : straight(^)=[SW,NW]      left(<)=[SW,NW,NE]
 *   From v : straight(v)=[NE,SE]      left(>)=[NE,SE,SW]
 *   From > : straight(>)=[NW,NE]      left(^)=[NW,NE,SE]
 *   From < : straight(<)=[SE,SW]      left(v)=[SE,SW,NW]
 *
 * Readers-writers pattern: same-direction cars share quadrant locks
 * HOL priority: based on when a car reaches front of its lane queue
 */


#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <semaphore.h>
#include <sys/time.h>



// Constants
#define NUM_CARS    8
#define DELTA_L     5
#define DELTA_S     4
#define DELTA_R     3
#define STOP_TIME   2

// Quadrant indices
#define QNW 0
#define QNE 1
#define QSW 2
#define QSE 3

// Direction indices
#define DIR_N 0
#define DIR_S 1
#define DIR_E 2
#define DIR_W 3

// Car state
#define STATE_NOT_ARRIVED 0
#define STATE_WAITING     1
#define STATE_CROSSING    2
#define STATE_EXITED      3

// Data types
typedef struct {
    int cid;
    double arrival_time;
    char dir_original;
    char dir_target;
} car_info;

// Global state
static struct timeval g_start_time;

// Readers/writers per direction per quadrant
static int reader_count[4][4];           // [dir_index][quadrant]
static pthread_mutex_t reader_mutex[4];  // one per direction
static pthread_mutex_t quadrant_lock[4]; // one per quadrant

// Per-direction queue
static int dir_queue[4][NUM_CARS];
static int dir_queue_size[4];
static int dir_queue_front[4];
static pthread_mutex_t queue_mutex[4];
static pthread_cond_t  hol_cond[4];

// Car states and HOL timestamps
static int    car_state[NUM_CARS];
static double car_hol_time[NUM_CARS];
static pthread_mutex_t state_mutex;
static pthread_cond_t  state_cond;

static car_info cars[NUM_CARS];

// Utility functions

static double elapsed_time(void) {
    struct timeval now;
    gettimeofday(&now, NULL);
    return (now.tv_sec - g_start_time.tv_sec) +
           (now.tv_usec - g_start_time.tv_usec) / 1.0e6;
}

static void print_msg(int cid, const char *action) {
    double t = elapsed_time();
    printf("Time %.1f: Car %d (%c %c) %s\n",
           t, cid + 1,
           cars[cid].dir_original, cars[cid].dir_target,
           action);
    fflush(stdout);
}

// Spin for crossing time (uses sleep)
static void Spin(int seconds) {
    sleep(seconds);
}

static int dir_index(char d) {
    switch (d) {
        case '^': return DIR_N;
        case 'v': return DIR_S;
        case '>': return DIR_E;
        case '<': return DIR_W;
    }
    return -1;
}

// 0=right, 1=straight, 2=left
static int turn_type(char orig, char target) {
    if (orig == target) return 1;
    // Right turns
    if ((orig == '^' && target == '>') ||
        (orig == 'v' && target == '<') ||
        (orig == '>' && target == 'v') ||
        (orig == '<' && target == '^'))
        return 0;
    return 2;
}

static int crossing_time(int ttype) {
    if (ttype == 0) return DELTA_R;
    if (ttype == 1) return DELTA_S;
    return DELTA_L;
}


// Get quadrants needed. Right turns return 0 quadrants.

static int get_quadrants(char orig, char target, int quads[3]) {
    int tt = turn_type(orig, target);
    if (tt == 0) return 0;

    switch (orig) {
    case '^':
        quads[0] = QSW; quads[1] = QNW;
        if (tt == 2) { quads[2] = QNE; return 3; }
        return 2;
    case 'v':
        quads[0] = QNE; quads[1] = QSE;
        if (tt == 2) { quads[2] = QSW; return 3; }
        return 2;
    case '>':
        quads[0] = QNW; quads[1] = QNE;
        if (tt == 2) { quads[2] = QSE; return 3; }
        return 2;
    case '<':
        quads[0] = QSE; quads[1] = QSW;
        if (tt == 2) { quads[2] = QNW; return 3; }
        return 2;
    }
    return 0;
}

/*
 * Acquire quadrants using the readers-writers pattern.
 * Same-direction cars (readers) share; different directions (writers) are exclusive.
 */
static void acquire_quadrants(int di, int quads[], int nquads) {
    for (int i = 0; i < nquads; i++) {
        int q = quads[i];
        pthread_mutex_lock(&reader_mutex[di]);
        reader_count[di][q]++;
        if (reader_count[di][q] == 1) {
            // First reader: acquire quadrant lock
            pthread_mutex_unlock(&reader_mutex[di]);
            pthread_mutex_lock(&quadrant_lock[q]);
            pthread_mutex_lock(&reader_mutex[di]);
        }
        pthread_mutex_unlock(&reader_mutex[di]);
    }
}


// Release quadrants. Last reader releases the lock.

static void release_quadrants(int di, int quads[], int nquads) {
    for (int i = 0; i < nquads; i++) {
        int q = quads[i];
        pthread_mutex_lock(&reader_mutex[di]);
        reader_count[di][q]--;
        if (reader_count[di][q] == 0) {
            pthread_mutex_unlock(&quadrant_lock[q]);
        }
        pthread_mutex_unlock(&reader_mutex[di]);
    }
}


static void ArriveIntersection(int cid) {
    int di = dir_index(cars[cid].dir_original);

    // Sleep until arrival time
    double now = elapsed_time();
    double wait = cars[cid].arrival_time - now;
    if (wait > 0) usleep((useconds_t)(wait * 1e6));

    print_msg(cid, "arriving");

    // Stop for 2 seconds
    sleep(STOP_TIME);

    // Add self to direction queue
    pthread_mutex_lock(&queue_mutex[di]);
    int my_pos = dir_queue_size[di];
    dir_queue[di][my_pos] = cid;
    dir_queue_size[di]++;

    // Wait until I am at the head of queue (HOL)
    while (dir_queue[di][dir_queue_front[di]] != cid) {
        pthread_cond_wait(&hol_cond[di], &queue_mutex[di]);
    }
    pthread_mutex_unlock(&queue_mutex[di]);

    // Record HOL time and set state to WAITING
    pthread_mutex_lock(&state_mutex);
    car_state[cid] = STATE_WAITING;
    car_hol_time[cid] = elapsed_time();
    pthread_cond_broadcast(&state_cond);
    pthread_mutex_unlock(&state_mutex);

    /*
     * Priority check: wait until no car at OTHER stop signs that
     * became HOL before me is still WAITING (stuck).
     * Same-direction cars are exempt (back-to-back).
     */
    pthread_mutex_lock(&state_mutex);
    while (1) {
        int blocked = 0;
        for (int i = 0; i < NUM_CARS; i++) {
            if (i == cid) continue;
            if (dir_index(cars[i].dir_original) == di) continue;
            if (car_state[i] == STATE_WAITING &&
                car_hol_time[i] >= 0 &&
                car_hol_time[i] < car_hol_time[cid]) {
                blocked = 1;
                break;
            }
        }
        if (!blocked) break;
        pthread_cond_wait(&state_cond, &state_mutex);
    }
    pthread_mutex_unlock(&state_mutex);
}

static void CrossIntersection(int cid) {
    int di = dir_index(cars[cid].dir_original);
    int quads[3];
    int nquads = get_quadrants(cars[cid].dir_original, cars[cid].dir_target, quads);
    int tt = turn_type(cars[cid].dir_original, cars[cid].dir_target);
    int ctime = crossing_time(tt);

    // Acquire quadrant locks (readers-writers)
    if (nquads > 0) {
        acquire_quadrants(di, quads, nquads);
    }

    // Release HOL so next car in same direction can proceed
    pthread_mutex_lock(&queue_mutex[di]);
    dir_queue_front[di]++;
    pthread_cond_broadcast(&hol_cond[di]);
    pthread_mutex_unlock(&queue_mutex[di]);

    // Update state to CROSSING
    pthread_mutex_lock(&state_mutex);
    car_state[cid] = STATE_CROSSING;
    pthread_cond_broadcast(&state_cond);
    pthread_mutex_unlock(&state_mutex);

    print_msg(cid, "crossing");

    // Simulate crossing
    Spin(ctime);
}


static void ExitIntersection(int cid) {
    int di = dir_index(cars[cid].dir_original);
    int quads[3];
    int nquads = get_quadrants(cars[cid].dir_original, cars[cid].dir_target, quads);

    // Release quadrant locks
    if (nquads > 0) {
        release_quadrants(di, quads, nquads);
    }

    // Update state
    pthread_mutex_lock(&state_mutex);
    car_state[cid] = STATE_EXITED;
    pthread_cond_broadcast(&state_cond);
    pthread_mutex_unlock(&state_mutex);

    print_msg(cid, "exiting");
}

// Car thread
static void *Car(void *arg) {
    int cid = *(int *)arg;
    free(arg);

    ArriveIntersection(cid);
    CrossIntersection(cid);
    ExitIntersection(cid);

    return NULL;
}

// Init
static void init_all(void) {
    pthread_mutex_init(&state_mutex, NULL);
    pthread_cond_init(&state_cond, NULL);

    for (int i = 0; i < 4; i++) {
        pthread_mutex_init(&quadrant_lock[i], NULL);
        pthread_mutex_init(&reader_mutex[i], NULL);
        pthread_mutex_init(&queue_mutex[i], NULL);
        pthread_cond_init(&hol_cond[i], NULL);
        dir_queue_size[i] = 0;
        dir_queue_front[i] = 0;
        for (int j = 0; j < 4; j++)
            reader_count[i][j] = 0;
    }

    for (int i = 0; i < NUM_CARS; i++) {
        car_state[i] = STATE_NOT_ARRIVED;
        car_hol_time[i] = -1.0;
    }
}

int main(void) {
    // Arrival pattern
    cars[0] = (car_info){0, 1.1, '^', '^'};
    cars[1] = (car_info){1, 2.2, '^', '^'};
    cars[2] = (car_info){2, 3.3, '^', '<'};
    cars[3] = (car_info){3, 4.4, 'v', 'v'};
    cars[4] = (car_info){4, 5.5, 'v', '>'};
    cars[5] = (car_info){5, 6.6, '^', '^'};
    cars[6] = (car_info){6, 7.7, '>', '^'};
    cars[7] = (car_info){7, 8.8, '<', '^'};

    init_all();
    gettimeofday(&g_start_time, NULL);

    pthread_t threads[NUM_CARS];
    for (int i = 0; i < NUM_CARS; i++) {
        int *arg = malloc(sizeof(int));
        *arg = i;
        pthread_create(&threads[i], NULL, Car, arg);
    }

    for (int i = 0; i < NUM_CARS; i++) {
        pthread_join(threads[i], NULL);
    }

    printf("\nAll cars have exited the intersection.\n");
    return 0;
}
