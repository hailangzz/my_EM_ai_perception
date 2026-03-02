#ifndef _RKNN_UTILS_HPP_
#define _RKNN_UTILS_HPP_

#include "rknn_api.h"
#include <stdio.h>
#include <stdlib.h>

void dump_tensor_attr(rknn_tensor_attr *attr);

unsigned char *load_data(FILE *fp, size_t ofst, size_t sz);

unsigned char *load_model(const char *filename, int *model_size);

int get_rknn_version(rknn_context &ctx, rknn_sdk_version &version);

int get_rknn_model_inputs_arrs(rknn_context &ctx, rknn_input_output_num &io_num, rknn_tensor_attr input_attrs[]);

int get_rknn_model_outputs_arrs(rknn_context &ctx, rknn_input_output_num &io_num, rknn_tensor_attr output_attrs[]);

int get_rknn_model_io_num(rknn_context &ctx, rknn_input_output_num &io_num);

#endif
