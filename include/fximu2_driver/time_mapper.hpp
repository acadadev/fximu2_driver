#ifndef FXIMU2_DRIVER_TIME_MAPPER_HPP_
// copied from fximu_driver (FXIMU3F), namespace changed; the algorithm is unchanged
#define FXIMU2_DRIVER_TIME_MAPPER_HPP_

#include <algorithm>
#include <cstdint>

namespace drivers
{
  namespace fximu2_driver
  {

    // Maps device time (free running rtc, since device power up) to host time, without sending anything to the device.
    //
    // For every packet: d = host_receive_time - device_sample_time = clock_offset + transport_delay.
    // transport_delay is never negative and has a small, fairly constant minimum, so the lowest d seen recently
    // is clock_offset + minimum_delay, and every jitter spike sits above it.
    //
    // offset = min(offset + drift_bound * elapsed, d)
    //
    // between new minimums the estimate creeps up at drift_bound, which covers the rate difference between the
    // device crystal and the host clock. any lower d pulls it straight down. jitter never pulls it up.
    //
    // if the host clock steps forward (ntp step), d stays far above the estimate. after reset_count packets like
    // that, the estimate jumps to the lowest d seen during that run.
    // if device time goes backwards (device restarted), the estimate starts over.
    class PassiveTimeMapper
    {
      public:

        PassiveTimeMapper(double drift_bound_ppm, int64_t reset_threshold_ns, uint32_t reset_count)
        : m_drift_bound(drift_bound_ppm * 1e-6),
          m_reset_threshold_ns(reset_threshold_ns),
          m_reset_count(reset_count) {}

        void reset() {
          m_initialized = false;
          m_above_count = 0;
        }

        // returns device_ns mapped to the host clock
        int64_t update(int64_t device_ns, int64_t host_rx_ns) {

          const int64_t d = host_rx_ns - device_ns;

          if(!m_initialized || device_ns < m_last_device_ns) {
            if(m_initialized) { m_restarts++; }
            m_offset_ns = d;
            m_last_device_ns = device_ns;
            m_above_count = 0;
            m_initialized = true;
            return device_ns + m_offset_ns;
          }

          const int64_t elapsed_ns = device_ns - m_last_device_ns;
          m_last_device_ns = device_ns;

          const int64_t creep_ns = static_cast<int64_t>(static_cast<double>(elapsed_ns) * m_drift_bound);
          m_offset_ns = std::min(m_offset_ns + creep_ns, d);

          // host clock stepped forward: d stays far above the estimate
          if(d - m_offset_ns > m_reset_threshold_ns) {
            m_above_min_ns = (m_above_count == 0) ? d : std::min(m_above_min_ns, d);
            if(++m_above_count >= m_reset_count) {
              m_offset_ns = m_above_min_ns;
              m_above_count = 0;
              m_jumps++;
            }
          } else {
            m_above_count = 0;
          }

          m_last_delay_ns = d - m_offset_ns;          // this packet's delay above the minimum, for diagnostics
          return device_ns + m_offset_ns;
        }

        int64_t offset_ns() const { return m_offset_ns; }
        int64_t last_delay_ns() const { return m_last_delay_ns; }
        uint32_t restarts() const { return m_restarts; }
        uint32_t jumps() const { return m_jumps; }
        bool initialized() const { return m_initialized; }

      private:

        double m_drift_bound;
        int64_t m_reset_threshold_ns;
        uint32_t m_reset_count;

        bool m_initialized{false};
        int64_t m_offset_ns{0};
        int64_t m_last_device_ns{0};
        int64_t m_last_delay_ns{0};
        int64_t m_above_min_ns{0};
        uint32_t m_above_count{0};
        uint32_t m_restarts{0};
        uint32_t m_jumps{0};
    };

  }
}

#endif
