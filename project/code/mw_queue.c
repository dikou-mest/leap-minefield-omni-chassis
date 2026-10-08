#include "mw_queue.h"

// 队列初始化，将队头队尾及计数清零
void queue_init(queue_t* queue)
{
    if (queue == 0) return;
    queue->head = 0;
    queue->tail = 0;
    queue->count = 0;
}

// 清空队列
void queue_clear(queue_t* queue)
{
    queue_init(queue);
}

// 队列的写入
// 如果队列已经满了，新的数据会覆盖最老的数据（队头后移）
void queue_write(queue_t* queue, float data)
{
    if (queue == 0) return;

    // 把数据放入队尾
    queue->data[queue->tail] = data;
    queue->tail = (queue->tail + 1) % 500;

    // 增加数据元素计数，如果队列满则更新头指针覆盖
    if (queue->count < 500)
    {
        queue->count++;
    }
    else
    {
        queue->head = (queue->head + 1) % 500;
    }
}

// 队列的读取
// 如果队列为空，则返回 0.0f
float queue_read(queue_t* queue)
{
    if (queue == 0 || queue->count == 0) return 0.0f;

    float ret = queue->data[queue->head];
    queue->head = (queue->head + 1) % 500;
    queue->count--;

    return ret;
}

// 队列读取且立刻写入新数据，并返回老数据
// 这种写法常见于定长延迟滤波等应用
float queue_write_read(queue_t* queue, float data)
{
    float ret = 0.0f;

    if (queue == 0) return 0.0f;

    // 先读取老的数据
    if (queue->count > 0)
    {
        ret = queue_read(queue);
    }

    // 后写入新的数据
    queue_write(queue, data);

    return ret;
}