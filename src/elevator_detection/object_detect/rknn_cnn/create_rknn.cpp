#include "create_rknn.hpp"
#include "im2d.h"
#include "rga.h"

rknnCnn::rknnCnn()
{
}

rknnCnn::~rknnCnn()
{
    int ret = model_uinit();
}

int rknnCnn::model_init(const char *model_path)
{
    // load model
    printf("=== Loading mode path is : %s ===\n", model_path);
    int model_data_size = 0;
    model_data = load_model(model_path, &model_data_size); // model_data 的空间是在load_model() 函数中malloc出来的, 要在uinit函数中free资源
    if (NULL == model_data || model_data_size <= 0)
    {
        printf("model_data is null. \n");
        return 0;
    }

    // model_init
    int ret = get_rknn_init(ctx, model_data, model_data_size);
    if (ret <= 0)
    {
        printf("=== rknn_init error ret=%d\n", ret);
        return 0;
    }

    // rknn_sdk version
    ret = get_rknn_version(ctx, rknn_version);
    if (ret <= 0)
    {
        printf("== get_rknn_version error ret=%d\n", ret);
        return 0;
    }
    printf("=== sdk api version: %s\n", rknn_version.api_version);
    printf("=== driver version: %s\n", rknn_version.drv_version);

    return 1;
}

int rknnCnn::data_preprocess(cv::Mat &srcImg, rknn_input *inputs)
{
    int ret = get_rknn_model_io_num(ctx, io_num);
    if (ret <= 0)
    {
        printf("=== get_rknn_model_io_num error! ret=%d\n", ret);
        return 0;
    }

    rknn_tensor_attr input_attrs[io_num.n_input];
    memset(input_attrs, 0, sizeof(input_attrs));
    ret = get_rknn_model_inputs_arrs(ctx, io_num, input_attrs);
    if (ret <= 0)
    {
        printf("=== get_rknn_model_inputs_arrs error! ret=%d\n", ret);
        return 0;
    }

    int rknn_channel = 3;
    int rknn_width = 0;
    int rknn_height = 0;

    if (input_attrs[0].fmt == RKNN_TENSOR_NCHW)
    {
        rknn_channel = input_attrs[0].dims[1];
        rknn_height = input_attrs[0].dims[2];
        rknn_width = input_attrs[0].dims[3];
    }
    else
    {
        rknn_height = input_attrs[0].dims[1];
        rknn_width = input_attrs[0].dims[2];
        rknn_channel = input_attrs[0].dims[3];
    }

    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].size = rknn_width * rknn_height * rknn_channel;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].pass_through = 0;

    int img_w = srcImg.cols;
    int img_h = srcImg.rows;

    // 若输入的图像分辨率和模型的输入的大小不一致，将输入图像分辨率resize到网络输入大小
    if (img_w != rknn_width || img_h != rknn_height)
    {
        // printf("=== resize with RGA, rknn_height:%d, rknn_width:%d\n", rknn_height, rknn_width);
        if (nullptr == resize_buf)
        {
            resize_buf = malloc(rknn_height * rknn_width * rknn_channel); // 注意内存释放
        }
        memset(resize_buf, 0x00, rknn_height * rknn_width * rknn_channel);

        // init rga context
        rga_buffer_t src;
        rga_buffer_t dst;
        im_rect src_rect;
        im_rect dst_rect;
        memset(&src_rect, 0, sizeof(src_rect));
        memset(&dst_rect, 0, sizeof(dst_rect));
        memset(&src, 0, sizeof(src));
        memset(&dst, 0, sizeof(dst));

        src = wrapbuffer_virtualaddr((void *)srcImg.data, img_w, img_h, RK_FORMAT_RGB_888);
        dst = wrapbuffer_virtualaddr((void *)resize_buf, rknn_width, rknn_height, RK_FORMAT_RGB_888);
        ret = imcheck(src, dst, src_rect, dst_rect);

        if (IM_STATUS_NOERROR != ret)
        {
            printf("=== model_preprocess lines %d, check error! %s", __LINE__, imStrError((IM_STATUS)ret));
            printf("===  netwoek input init failed!");
        }
        IM_STATUS STATUS = imresize(src, dst);
        if (IM_STATUS_SUCCESS != STATUS)
        {
            printf("=== Error, imresize failed error! \n");
            return 0;
        }
#if 0
        cv::Mat resize_img(cv::Size(rknn_width, rknn_height), CV_8UC3, resize_buf);
        cv::imwrite("resize_input.jpg", resize_img);
#endif

        inputs[0].buf = resize_buf;
    }
    else
    {
        inputs[0].buf = (void *)srcImg.data;
    }

    return 1;
}

int rknnCnn::data_preprocess(cv::Mat &srcImg, im_rect &rect, rknn_input *inputs)
{
    if (NULL != crop_buf || nullptr != crop_buf)
    {
        free(crop_buf);
        crop_buf = nullptr;
    }

    int img_w = srcImg.cols;
    int img_h = srcImg.rows;
    if (rect.x < 0 || rect.y < 0 || rect.width < 0 || rect.height < 0)
    {
        printf("=== Error, roi rect is error. rect = [%d, %d, %d, %d] \n", rect.x, rect.y, rect.width, rect.height);
        return 0;
    }

    if (img_w < 0 || img_h < 0)
    {
        printf("=== Error, input srcImage is error. SrcImg width = %d, height = %d \n", img_w, img_h);
        return 0;
    }

    int ret = get_rknn_model_io_num(ctx, io_num);
    if (ret <= 0)
    {
        printf("=== get_rknn_model_io_num error! ret=%d\n", ret);
        return 0;
    }

    rknn_tensor_attr input_attrs[io_num.n_input];
    memset(input_attrs, 0, sizeof(input_attrs));

    ret = get_rknn_model_inputs_arrs(ctx, io_num, input_attrs);
    if (ret <= 0)
    {
        printf("=== check rknn_model inputs_arrs error! ret=%d\n", ret);
        return 0;
    }

    int rknn_channel = 0;
    int rknn_width = 0;
    int rknn_height = 0;

    if (input_attrs[0].fmt == RKNN_TENSOR_NCHW)
    {
        rknn_channel = input_attrs[0].dims[1];
        rknn_height = input_attrs[0].dims[2];
        rknn_width = input_attrs[0].dims[3];
    }
    else
    {
        rknn_height = input_attrs[0].dims[1];
        rknn_width = input_attrs[0].dims[2];
        rknn_channel = input_attrs[0].dims[3];
    }

    // printf("model input height=%d, width=%d, channel=%d\n", rknn_height, rknn_width, rknn_channel);

    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].size = rknn_width * rknn_height * rknn_channel;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].pass_through = 0;

    // 如果输入的 ROI 区域和图像尺寸一致, 则不需要进行 crop
    if (0 == rect.x && 0 == rect.y && rect.width == img_w && rect.height == img_h)
    {
        // 若输入的图像分辨率和模型的输入的大小不一致，将输入图像分辨率resize到网络输入大小
        if (img_w != rknn_width || img_h != rknn_height)
        {
            // printf("=== resize with RGA, rknn_height:%d, rknn_width:%d. \n", rknn_height, rknn_width);
            if (nullptr == resize_buf)
            {
                resize_buf = malloc(rknn_height * rknn_width * rknn_channel); // 注意内存释放
            }
            memset(resize_buf, 0x00, rknn_height * rknn_width * rknn_channel);

            // init rga context
            rga_buffer_t src;
            rga_buffer_t dst;
            im_rect src_rect;
            im_rect dst_rect;

            memset(&src_rect, 0, sizeof(src_rect));
            memset(&dst_rect, 0, sizeof(dst_rect));
            memset(&src, 0, sizeof(src));
            memset(&dst, 0, sizeof(dst));

            src = wrapbuffer_virtualaddr((void *)srcImg.data, img_w, img_h, RK_FORMAT_RGB_888);
            dst = wrapbuffer_virtualaddr((void *)resize_buf, rknn_width, rknn_height, RK_FORMAT_RGB_888);
            ret = imcheck(src, dst, src_rect, dst_rect);

            if (IM_STATUS_NOERROR != ret)
            {
                printf("=== data_preprocess imresize lines %d, check error! %s\n", __LINE__, imStrError((IM_STATUS)ret));
                return 0;
            }
            IM_STATUS STATUS = imresize(src, dst);
            if (IM_STATUS_SUCCESS != STATUS)
            {
                printf("=== Error, imresize failed error! \n");
                return 0;
            }

            inputs[0].buf = resize_buf;
            // cv::Mat buf_img(cv::Size(rknn_width, rknn_height), CV_8UC3, resize_buf);
            // cv::imwrite("resize_buf1.jpg", buf_img);
        }
        else
        {
            inputs[0].buf = (void *)srcImg.data;
        }
    }
    else
    {
        // 输入的 ROI 和图像不一致, 需要先调用 rga 做crop 再进行 resize
        rga_buffer_t src;
        rga_buffer_t dst;
        im_rect src_rect;
        im_rect dst_rect;
        memset(&src_rect, 0, sizeof(src_rect));
        memset(&dst_rect, 0, sizeof(dst_rect));
        memset(&src, 0, sizeof(src));
        memset(&dst, 0, sizeof(dst));

        if (nullptr == crop_buf || NULL == crop_buf)
        {
            crop_buf = malloc(rect.width * rect.height * rknn_channel); // 由于每个roi的区域不一致, 需要每次重新申请内存, 且注意内存释放
        }
        memset(crop_buf, 0x00, rect.width * rect.height * rknn_channel);

        src = wrapbuffer_virtualaddr((void *)srcImg.data, img_w, img_h, RK_FORMAT_RGB_888);
        dst = wrapbuffer_virtualaddr((void *)crop_buf, rect.width, rect.height, RK_FORMAT_RGB_888);

        ret = imcheck(src, dst, src_rect, dst_rect);
        if (IM_STATUS_NOERROR != ret)
        {
            printf("=== Error, img_crop imcheck lines %d, check error! %s\n", __LINE__, imStrError((IM_STATUS)ret));
            return 0;
        }

        // 用 rga 取 roi
        IM_STATUS STATUS = imcrop(src, dst, rect);
        if (IM_STATUS_SUCCESS != STATUS)
        {
            printf("=== Error, imcrop failed error! \n");
            return 0;
        }
        printf("Info, imcrop successs, crop with RGA.\n");

        // 取完 roi, 如果 roi 的区域和模型输入尺寸一致, 则直接将 roi 区域输入模型中; 否则需要resize
        if (rect.width == rknn_width && rect.height == rknn_height)
        {
            inputs[0].buf = crop_buf;
            // cv::Mat buf_img(cv::Size(rect.width, rect.height), CV_8UC3, crop_buf);
            // cv::imwrite("crop_buf1.jpg", buf_img);
        }
        else
        {
            if (nullptr == resize_buf)
            {
                resize_buf = malloc(rknn_height * rknn_width * rknn_channel); // 注意内存释放
            }
            memset(resize_buf, 0x00, rknn_height * rknn_width * rknn_channel);

            // 对 roi 区域进行resize 到模型输入尺寸
            // printf("====================== rect = [%d, %d, %d, %d] ==========\n", rect.x, rect.y, rect.width, rect.height);
            rga_buffer_t roi_dst;
            im_rect roi_dst_rect;

            memset(&roi_dst, 0, sizeof(roi_dst));
            memset(&roi_dst_rect, 0, sizeof(roi_dst_rect));
            roi_dst = wrapbuffer_virtualaddr((void *)resize_buf, rknn_width, rknn_height, RK_FORMAT_RGB_888);

            ret = imcheck(dst, roi_dst, dst_rect, roi_dst_rect);
            if (IM_STATUS_NOERROR != ret)
            {
                printf("=== roi_dst_rect imresize lines %d, check error! %s\n", __LINE__, imStrError((IM_STATUS)ret));
                return 0;
            }

            IM_STATUS STATUS = imresize(dst, roi_dst);
            if (IM_STATUS_SUCCESS != STATUS)
            {
                printf("=== Error, resize_buf failed error! \n");
                return 0;
            }

            inputs[0].buf = resize_buf;
            printf("Info, imresize successs, resize with RGA.\n");
            // cv::Mat buf_img(cv::Size(rknn_width, rknn_height), CV_8UC3, resize_buf);
            // cv::imwrite("./crop_resize_buf.jpg", buf_img);
        }
    }

    return 1;
}

int rknnCnn::model_inference(rknn_input *inputs, rknn_output *outputs)
{
    for (int i = 0; i < io_num.n_output; i++)
    {
        outputs[i].want_float = 0;
    }

    // 将输入放入到 rknn_input 放入到 ctx 中
    int ret = get_rknn_inputs_set(ctx, io_num, inputs);
    if (ret <= 0)
    {
        printf("== get_rknn_inputs_set failed!");
        return 0;
    }

    ret = get_rknn_run(ctx);
    if (ret <= 0)
    {
        printf("== get_rknn_run failed!");
    }

    // 将网络输出从 ctx 取出放入到 outputs 中
    ret = get_rknn_outputs(ctx, io_num, outputs);
    if (ret <= 0)
    {
        printf("== get_rknn_outputs failed!");
        return 0;
    }

    // 得到网络每层的反量化值(一个模型的输出的反量化值是同一组, 只需要取一次)
    if (out_scales.empty() || out_zps.empty())
    {
        out_scales.clear();
        out_zps.clear();

        rknn_tensor_attr output_attrs[io_num.n_output];
        memset(output_attrs, 0, sizeof(output_attrs));

        int ret = get_rknn_model_outputs_arrs(ctx, io_num, output_attrs);
        if (ret <= 0)
        {
            printf("=== check get_rknn_model_outputs_arrs error! ret = %d.\n", ret);
            return 0;
        }

        for (int i = 0; i < io_num.n_output; ++i)
        {
            out_scales.push_back(output_attrs[i].scale);
            out_zps.push_back(output_attrs[i].zp);
        }
    }

    // 由于 crop 的 roi 每个都不一致, 因此每次 model_inference 后需要释放 crop_buf 资源
    if (NULL != crop_buf || nullptr != crop_buf)
    {
        // printf("=== free crop_buf success.\n");
        free(crop_buf);
        crop_buf = nullptr;
    }

    return 1;
}

int rknnCnn::model_outputs_release(rknn_output *outputs)
{
    int ret = get_rknn_outputs_release(ctx, io_num, outputs);
    if (ret <= 0)
    {
        printf("=== model_outputs_release error! ret = %d\n", ret);
        return 0;
    }
    return 1;
}

int rknnCnn::model_uinit()
{
    int ret = get_rknn_destroy(ctx);

    if (ctx)
    {
        ctx = 0;
    }

    if (NULL != model_data)
    {
        free(model_data);
        model_data = NULL;
    }

    if (!out_scales.empty() || !out_zps.empty())
    {
        out_scales.clear();
        out_zps.clear();
    }

    if (nullptr != resize_buf || NULL != resize_buf)
    {
        free(resize_buf);
        resize_buf = nullptr;
    }

    if (nullptr != crop_buf || NULL != crop_buf)
    {
        free(crop_buf);
        crop_buf = nullptr;
    }

    return ret;
}
