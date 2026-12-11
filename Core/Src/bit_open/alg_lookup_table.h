
#ifndef ALG_LOOKUP_TABLE_H
#define ALG_LOOKUP_TABLE_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "lib_math.h"
#include "lib_filter.h"
#include "ins.h"

    typedef enum
    {
        ALG_LOOKUP_TABLE_OK = 0,
        ALG_LOOKUP_TABLE_ERR_NULL = -1,
        ALG_LOOKUP_TABLE_ERR_SIZE = -2,
        ALG_LOOKUP_TABLE_ERR_INPUT_INVALID = -3,
    } alg_lookup_table_status_t;

    typedef enum
    {
        ASCENDING_ORDER,
        DESCENDING_ORDER
    } LookupTableOrder_TypeDef;

    typedef struct alg_lookup_table
    {
        float input_min;
        float input_max;
        float output_min;
        float output_max;
        int size;
        LookupTableOrder_TypeDef order;
        const float *input_array;
        const float *output_array;
    } alg_lookup_table_t;

    int alg_lookup_table_init(alg_lookup_table_t *table, const float *input_array, const float *output_array, int size);
    float alg_lookup_table_query(const alg_lookup_table_t *table, float input);
    
#ifdef __cplusplus
}
#endif

#endif
