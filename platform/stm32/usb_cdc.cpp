#include "platform/stm32/usb_cdc.hpp"
#include "platform/stm32/uart_port.hpp"
#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <atomic>
#include <cstddef>
#include <cstring>
#include <stdint.h>
#include <sys/types.h>

namespace platform{

    // 批量端点的包长。usbd_conf.c 里 hpcd_USB_OTG_HS.Init.speed 是
    // PCD_SPEED_FULL，枚举成全速设备，所以端点是 64 字节。
    // PCD_SPEED_HIGH，这里要跟着换成 CDC_DATA_HS_MAX_PACKET_SIZE(512)。
    namespace{
        constexpr std::size_t endpoint_packet_size = CDC_DATA_FS_MAX_PACKET_SIZE;
    }

    void UsbCdc::onConfigFromIsr() noexcept{
        config_.store(true, std::memory_order_release);
        host_ready_.store(false, std::memory_order_release);
    }
    void UsbCdc::onDeconfigFromIsr() noexcept{
        config_.store(false, std::memory_order_release);
        host_ready_.store(false, std::memory_order_release);
        reset_pending_.store(true, std::memory_order_release);
    }
    void UsbCdc::onControlLineStateFromIsr(std::uint16_t state) noexcept{
        // CDC_SET_CONTROL_LINE_STATE 的 bit0 是 DTR。Mac/Linux 打开
        // /dev/cu.usbmodem 后会置位；终端关闭后清零。
        host_ready_.store((state & 0x0001U) != 0U,
                          std::memory_order_release);
    }
    std::size_t UsbCdc::onReceiveFromIsr(uint8_t* data, std::size_t size) noexcept{
        if(data == nullptr || size == 0U){
            return 0U;
        }

        return rx_.pushFromIsr(data, size);
    }
    void UsbCdc::onTransmitCompleteFromIsr() noexcept{
        tx_complete_.store(true, std::memory_order_release);
    }
    bool UsbCdc::popRxByte(uint8_t& byte) noexcept{
        return rx_.pop(byte);
    }
    std::size_t UsbCdc::popRx(uint8_t* destination, std::size_t capacity) noexcept{
        return rx_.pop(destination, capacity);
    }
    bool UsbCdc::appendTx(const uint8_t* data, std::size_t size) noexcept{
        if(data == nullptr || size == 0U){
            return false;
        }

        auto& length = tx_size_[filling_index];
        if(size > tx_capacity - length){
            return false;
        }

        std::memcpy(tx_[filling_index].data() + length, data, size);
        length += size;
        return true;
    }
    void UsbCdc::processTx() noexcept{
        if(reset_pending_.exchange(false, std::memory_order_acq_rel)){
            rx_.clear();
            tx_size_.fill(0U);
            filling_index = 0U;
            in_flight_index = -1;
            zlp_pending = false;
            tx_complete_.store(false, std::memory_order_release);
        }

        if(tx_complete_.exchange(false,std::memory_order_acq_rel)){
            if(in_flight_index >= 0){
                tx_size_[static_cast<uint8_t>(in_flight_index)] = 0U;
                in_flight_index = -1;
            }
        }

        if(!configured() || in_flight_index >= 0){
            return;
        }

        if(!hostReady()){
            // 主机尚未打开 CDC，清掉旧的待发数据；等 DTR 置位后从新鲜
            // 的 StateTopic 样本重新开始，不把枚举阶段的遥测发给主机。
            tx_size_.fill(0U);
            filling_index = 0U;
            zlp_pending = false;
            return;
        }

        /*
         零长包收尾。

         USB 的批量传输是靠“短包”（长度 < 端点包长）告诉主机传输结束的。
         上一次发的长度如果正好是 64 的整数倍，每个包都是满的，主机的
         bulk IN URB 就不会完成——它会一直挂着，直到下一批数据到来才顺带
         交付。表现是偶发的几毫秒延迟毛刺。ST 的 CDC 栈不会自动补这个包，
         得自己发。

         这里传的缓冲区指针只是占位：长度为 0 时底层不会去读它。
        */
        if(zlp_pending){
            if(CDC_Transmit_HS(tx_[filling_index].data(), 0U) == USBD_OK){
                zlp_pending = false;
            }
            return;
        }

        const std::size_t length = tx_size_[filling_index];
        if(length == 0U){
            return;
        }

        const uint8_t resule = CDC_Transmit_HS(tx_[filling_index].data(), static_cast<uint16_t>(length));
        if(resule == USBD_OK){
            zlp_pending = (length % endpoint_packet_size) == 0U;
            in_flight_index = static_cast<int8_t>(filling_index);
            filling_index ^= 1U;
        }
    }

    bool UsbCdc::configured() const noexcept{
        return config_.load(std::memory_order_acquire);
    }
    bool UsbCdc::hostReady() const noexcept{
        return configured() && host_ready_.load(std::memory_order_acquire);
    }
}
