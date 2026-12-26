#pragma once

#define MAX_TIMED_EVENT_NODES 10 /*  Define a maximum number of scheduled events. */
#define QUEUE_SIZE 96 /*  The loop-expanded program must fit. */
/* Urgent commands (stop, queue clear, DFU) bypass the movement queue and
 * keep their own small queue: three entries cover one burst of controls */
#define PRIORITY_QUEUE_SIZE 3
