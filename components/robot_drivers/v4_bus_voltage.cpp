#include "robot/v4_bus_voltage.hpp"
#include "bsp/esp-bsp.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#include <cmath>
#include <new>

namespace robot
{
namespace
{
constexpr adc_atten_t kAttenuation = ADC_ATTEN_DB_12;
constexpr unsigned kSampleCount = 2;

adc_cali_handle_t create_cali_handle(adc_unit_t unit, adc_channel_t channel, bool &is_curve)
{
    adc_cali_handle_t handle = nullptr;
    is_curve = false;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    {
        adc_cali_curve_fitting_config_t cfg = {};
        cfg.unit_id = unit;
        cfg.chan = channel;
        cfg.atten = kAttenuation;
        cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_cali_create_scheme_curve_fitting(&cfg, &handle) == ESP_OK)
        {
            is_curve = true;
            return handle;
        }
    }
#endif
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    {
        adc_cali_line_fitting_config_t cfg = {};
        cfg.unit_id = unit;
        cfg.atten = kAttenuation;
        cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_cali_create_scheme_line_fitting(&cfg, &handle) == ESP_OK)
        {
            is_curve = false;
            return handle;
        }
    }
#endif
    return nullptr;
}

void delete_cali_handle(adc_cali_handle_t handle, bool is_curve)
{
    if (handle == nullptr)
    {
        return;
    }
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (is_curve)
    {
        adc_cali_delete_scheme_curve_fitting(handle);
        return;
    }
#endif
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!is_curve)
    {
        adc_cali_delete_scheme_line_fitting(handle);
    }
#endif
}

} // namespace

struct V4BusVoltage::Impl
{
    adc_oneshot_unit_handle_t unit_handle = nullptr;
    adc_cali_handle_t cali_handle = nullptr;
    adc_channel_t channel = ADC_CHANNEL_0;
    float divider = 0.0f;
    bool cali_is_curve = false;
    bool initialized = false;

    ~Impl()
    {
        delete_cali_handle(cali_handle, cali_is_curve);
        cali_handle = nullptr;
        if (unit_handle != nullptr)
        {
            adc_oneshot_del_unit(unit_handle);
            unit_handle = nullptr;
        }
    }
};

V4BusVoltage::V4BusVoltage() = default;
V4BusVoltage::~V4BusVoltage() = default;

bool V4BusVoltage::initialize()
{
    impl_.reset();
    const auto *board = bsp_board_get_config();
    if (board == nullptr || board->bus_voltage_adc < 0 ||
        !std::isfinite(board->bus_voltage_divider) || board->bus_voltage_divider <= 0.0f)
    {
        return false;
    }

    adc_unit_t unit = ADC_UNIT_1;
    adc_channel_t channel = ADC_CHANNEL_0;
    if (adc_oneshot_io_to_channel(board->bus_voltage_adc, &unit, &channel) != ESP_OK)
    {
        return false;
    }
    // Never share or recreate ADC_UNIT_1 owned by esp_simplefoc InlineCurrentSense.
    if (unit == ADC_UNIT_1)
    {
        return false;
    }

    std::unique_ptr<Impl> next(new (std::nothrow) Impl());
    if (!next)
    {
        return false;
    }
    next->channel = channel;
    next->divider = board->bus_voltage_divider;

    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id = unit;
    if (adc_oneshot_new_unit(&unit_cfg, &next->unit_handle) != ESP_OK)
    {
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = kAttenuation,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(next->unit_handle, channel, &chan_cfg) != ESP_OK)
    {
        return false;
    }

    next->cali_handle = create_cali_handle(unit, channel, next->cali_is_curve);
    if (next->cali_handle == nullptr)
    {
        return false;
    }

    next->initialized = true;
    impl_ = std::move(next);
    return true;
}

bool V4BusVoltage::initialized() const
{
    return impl_ && impl_->initialized;
}

bool V4BusVoltage::read_mv(std::uint16_t &bus_mv)
{
    if (!impl_ || !impl_->initialized)
    {
        return false;
    }
    int sum_mv = 0;
    for (unsigned i = 0; i < kSampleCount; ++i)
    {
        int sample_mv = 0;
        if (adc_oneshot_get_calibrated_result(impl_->unit_handle, impl_->cali_handle,
                                              impl_->channel, &sample_mv) != ESP_OK)
        {
            return false;
        }
        sum_mv += sample_mv;
    }
    const float avg_mv = static_cast<float>(sum_mv) / static_cast<float>(kSampleCount);
    const float scaled_mv = avg_mv * impl_->divider;
    if (!std::isfinite(scaled_mv) || scaled_mv < 0.0f)
    {
        return false;
    }
    const long rounded = std::lround(scaled_mv);
    if (rounded >= 65535L)
    {
        bus_mv = 65535u;
    }
    else if (rounded <= 0L)
    {
        bus_mv = 0u;
    }
    else
    {
        bus_mv = static_cast<std::uint16_t>(rounded);
    }
    return true;
}

} // namespace robot
