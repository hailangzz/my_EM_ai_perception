#include "rknn_utils.hpp"

void dump_tensor_attr(rknn_tensor_attr *attr)
{
    printf("index=%d, name=%s, n_dims=%d, dims=[%d, %d, %d, %d], n_elems=%d, size=%d, fmt=%s, type=%s, qnt_type=%s, zp=%d, scale=%f\n",
           attr->index, attr->name, attr->n_dims, attr->dims[0], attr->dims[1], attr->dims[2], attr->dims[3],
           attr->n_elems, attr->size, get_format_string(attr->fmt), get_type_string(attr->type),
           get_qnt_type_string(attr->qnt_type), attr->zp, attr->scale);
}

unsigned char *load_data(FILE *fp, size_t ofst, size_t sz)
{
    unsigned char *data;
    int ret;

    data = NULL;

    if (NULL == fp)
    {
        printf("=== load_data Open file failed.\n");
        return NULL;
    }

    ret = fseek(fp, ofst, SEEK_SET);
    if (ret != 0)
    {
        printf("blob seek failure.\n");
        return NULL;
    }

    data = (unsigned char *)malloc(sz);
    if (data == NULL)
    {
        printf("buffer malloc failure.\n");
        return NULL;
    }

    ret = fread(data, 1, sz, fp);
    return data;
}

unsigned char *load_model(const char *filename, int *model_size)
{
    FILE *fp;
    unsigned char *data;

    fp = fopen(filename, "rb");
    if (NULL == fp)
    {
        printf("=== load_model Open file %s failed.\n", filename);
        return NULL;
    }

    fseek(fp, 0, SEEK_END);
    int size = ftell(fp);

    data = load_data(fp, 0, size);

    fclose(fp);

    *model_size = size;
    return data;
}

int get_rknn_model_io_num(rknn_context &ctx, rknn_input_output_num &io_num)
{
    int ret = rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (ret < 0)
    {
        printf("=== get_rknn_model_io_num error ret=%d\n", ret);
        return 0;
    }
    // printf("=== model input num: %d, output num: %d\n", io_num.n_input, io_num.n_output);
    return 1;
}

int get_rknn_model_inputs_arrs(rknn_context &ctx, rknn_input_output_num &io_num, rknn_tensor_attr input_attrs[])
{
    // printf("=== inputs arrs:");
    for (int i = 0; i < io_num.n_input; i++)
    {
        input_attrs[i].index = i;
        int ret = rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &(input_attrs[i]), sizeof(rknn_tensor_attr));
        if (ret < 0)
        {
            printf("=== get_rknn_model_inputs_arrs error ret=%d\n", ret);
            return 0;
        }
        // dump_tensor_attr(&(input_attrs[i]));
    }
    // printf("-----------------------\n");
    return 1;
}

int get_rknn_model_outputs_arrs(rknn_context &ctx, rknn_input_output_num &io_num, rknn_tensor_attr output_attrs[])
{
    // printf("=== outputs arrs:\n");
    for (int i = 0; i < io_num.n_output; i++)
    {
        output_attrs[i].index = i;
        int ret = rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &(output_attrs[i]), sizeof(rknn_tensor_attr));
        if (ret < 0)
        {
            printf("=== get_rknn_model_outputs_arrs error ret=%d\n", ret);
            return 0;
        }
        // dump_tensor_attr(&(output_attrs[i]));
    }
    // printf("------------------\n");
    return 1;
}

int get_rknn_version(rknn_context &ctx, rknn_sdk_version &version)
{
    int ret = rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &version, sizeof(rknn_sdk_version));
    if (ret < 0)
    {
        printf("=== get_rknn_version error ret=%d\n", ret);
        return 0;
    }
    return 1;
}

int get_rknn_init(rknn_context &ctx, unsigned char *model_data, int model_data_size)
{
    int ret = rknn_init(&ctx, model_data, model_data_size, 0, NULL);
    if (ret < 0)
    {
        printf("=== get_rknn_init error ret=%d\n", ret);
        return 0;
    }
    return 1;
}

int get_rknn_inputs_set(rknn_context &ctx, rknn_input_output_num &io_num, rknn_input *inputs)
{
    int ret = rknn_inputs_set(ctx, io_num.n_input, inputs);
    if (ret < 0)
    {
        printf("=== get_rknn_inputs_set error ret=%d\n", ret);
        return 0;
    }
    return 1;
}

int get_rknn_run(rknn_context &ctx)
{
    int ret = rknn_run(ctx, NULL);
    if (ret < 0)
    {
        printf("=== get_rknn_run ret=%d\n", ret);
        return 0;
    }

    return 1;
}

int get_rknn_outputs(rknn_context &ctx, rknn_input_output_num &io_num, rknn_output *outputs)
{
    int ret = rknn_outputs_get(ctx, io_num.n_output, outputs, NULL);
    if (ret < 0)
    {
        printf("=== get_rknn_outputs error ret=%d\n", ret);
        return 0;
    }
    return 1;
}

int get_rknn_outputs_release(rknn_context &ctx, rknn_input_output_num &io_num, rknn_output *outputs)
{
    int ret = rknn_outputs_release(ctx, io_num.n_output, outputs);
    if (ret < 0)
    {
        printf("=== rknn_outputs_release error ret=%d\n", ret);
        return 0;
    }
    return 1;
}

int get_rknn_destroy(rknn_context &ctx)
{
    int ret = rknn_destroy(ctx);
    if (ret < 0)
    {
        printf("=== get_rknn_destroy error ret=%d\n", ret);
        return 0;
    }
    return 1;
}