#include "alg_lookup_table.h"

#include <stddef.h>

static int alg_lookup_table_is_strict_monotonic(const float *input_array, int size, LookupTableOrder_TypeDef order)
{
	if (input_array == NULL || size < 2)
	{
		return 0;
	}

	// for (int i = 1; i < size; i++)
	// {
	// 	if (order == ASCENDING_ORDER)
	// 	{
	// 		if (!(input_array[i] > input_array[i - 1]))
	// 		{
	// 			return 0;
	// 		}
	// 	}
	// 	else
	// 	{
	// 		if (!(input_array[i] < input_array[i - 1]))
	// 		{
	// 			return 0;
	// 		}
	// 	}
	// }

	return 1;
}

static LookupTableOrder_TypeDef alg_lookup_table_detect_order(const float *input_array, int size)
{
	for (int i = 1; i < size; i++)
	{
		if (input_array[i] > input_array[i - 1])
		{
			return ASCENDING_ORDER;
		}
		if (input_array[i] < input_array[i - 1])
		{
			return DESCENDING_ORDER;
		}
	}

	return ASCENDING_ORDER;
}

int alg_lookup_table_init(alg_lookup_table_t *table, const float *input_array, const float *output_array, int size)
{
	if (table == NULL || input_array == NULL || output_array == NULL)
	{
		return ALG_LOOKUP_TABLE_ERR_NULL;
	}
	if (size < 2)
	{
		return ALG_LOOKUP_TABLE_ERR_SIZE;
	}

	table->size = size;
	table->input_array = input_array;
	table->output_array = output_array;

	table->order = alg_lookup_table_detect_order(input_array, size);

	if (!alg_lookup_table_is_strict_monotonic(input_array, size, table->order))
	{
		table->input_min = 0.0f;
		table->input_max = 0.0f;
		table->output_min = 0.0f;
		table->output_max = 0.0f;
		return ALG_LOOKUP_TABLE_ERR_INPUT_INVALID;
	}

	if (table->order == ASCENDING_ORDER)
	{
		table->input_min = input_array[0];
		table->input_max = input_array[size - 1];
	}
	else
	{
		table->input_min = input_array[size - 1];
		table->input_max = input_array[0];
	}

	float out_min = output_array[0];
	float out_max = output_array[0];
	for (int i = 1; i < size; i++)
	{
		if (output_array[i] < out_min)
		{
			out_min = output_array[i];
		}
		if (output_array[i] > out_max)
		{
			out_max = output_array[i];
		}
	}
	table->output_min = out_min;
	table->output_max = out_max;

	return ALG_LOOKUP_TABLE_OK;
}

float alg_lookup_table_query(const alg_lookup_table_t *table, float input)
{
	if (table == NULL || table->input_array == NULL || table->output_array == NULL || table->size < 2)
	{
		return 0.0f;
	}

	const int size = table->size;
	const float *x = table->input_array;
	const float *y = table->output_array;

	if (input <= table->input_min)
	{
		const int idx = (table->order == ASCENDING_ORDER) ? 0 : (size - 1);
		return y[idx];
	}
	if (input >= table->input_max)
	{
		const int idx = (table->order == ASCENDING_ORDER) ? (size - 1) : 0;
		return y[idx];
	}

	int lo = 0;
	int hi = size - 1;
	while ((hi - lo) > 1)
	{
		const int mid = (lo + hi) >> 1;
		const float xmid = x[mid];
		if (table->order == ASCENDING_ORDER)
		{
			if (input < xmid)
			{
				hi = mid;
			}
			else
			{
				lo = mid;
			}
		}
		else
		{
			if (input > xmid)
			{
				hi = mid;
			}
			else
			{
				lo = mid;
			}
		}
	}

	const float x0 = x[lo];
	const float x1 = x[lo + 1];
	const float y0 = y[lo];
	const float y1 = y[lo + 1];

	const float denom = (x1 - x0);
	if (denom == 0.0f)
	{
		return y0;
	}

	const float t = (input - x0) / denom;
	return y0 + (y1 - y0) * t;
}

