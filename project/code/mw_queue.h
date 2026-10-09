#ifndef MW_QUEUE_H
#define MW_QUEUE_H 

#include "common_typedef.h"


// 函数声明
void queue_init(queue_t* queue);
void queue_clear(queue_t* queue);
void queue_write(queue_t* queue, float data);
float queue_read(queue_t* queue);
float queue_write_read(queue_t* queue, float data);

#endif