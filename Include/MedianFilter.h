#ifndef MEDIAN_FILTER_HPP
#define MEDIAN_FILTER_HPP

#include <vector>
#include <algorithm>
#include <cassert>

/**
 * @brief 实时中值滤波器
 *
 * 维护一个固定大小的滑动窗口，每输入一个新数据，
 * 返回窗口内所有数据的中位数。
 * 使用方法：MedianFilter<double> Filter(5);创建一个窗口大小为5的中值滤波器（窗口大小建议为奇数）
 * @tparam T 数据类型（float, double, int 等）
 */
template<typename T>
class MedianFilter {
public:
    /**
     * @brief 构造函数
     * @param windowSize 滑动窗口大小（建议奇数，通常3~15之间）
     */
    explicit MedianFilter(size_t windowSize)
        : m_windowSize(windowSize)
        , m_buffer(windowSize)          // 预分配环形缓冲区
        , m_isFull(false)
        , m_index(0)
    {
        assert(windowSize > 0);
    }

    /**
     * @brief 重置滤波器状态，清空窗口数据
     */
    void reset() {
        m_buffer.assign(m_windowSize, T());
        m_isFull = false;
        m_index = 0;
    }

    /**
     * @brief 输入新数据，返回滤波后的值（当前窗口的中位数）
     * @param value 原始输入值
     * @return 中值滤波后的结果
     */
    T update(T value) {
        // 1. 将新值存入环形缓冲区
        m_buffer[m_index] = value;
        m_index = (m_index + 1) % m_windowSize;

        // 2. 判断窗口是否已满（首次填满后一直为满）
        if (!m_isFull && m_index == 0) {
            m_isFull = true;
        }

        // 3. 计算当前有效数据的中位数
        return computeMedian();
    }

    /**
     * @brief 获取当前窗口的中位数（不输入新数据）
     * @return 中位数
     */
    T getCurrentMedian() const {
        return computeMedian();
    }

    /**
     * @brief 获取当前窗口是否已满（用于调试）
     */
    bool isWindowFull() const {
        return m_isFull;
    }

    /**
     * @brief 获取窗口大小
     */
    size_t getWindowSize() const {
        return m_windowSize;
    }

private:
    /**
     * @brief 计算当前缓冲区中的中位数
     *
     * 如果窗口未满，只使用已存入的数据（从 m_buffer[0] 到当前最新数据）。
     * 使用 std::nth_element 部分排序，复杂度 O(N)，N ≤ windowSize。
     *
     * @return 中位数值
     */
    T computeMedian() const {
        size_t validSize = m_isFull ? m_windowSize : m_index;
        if (validSize == 0) {
            return T();   // 未输入任何数据时返回默认值
        }

        // 复制有效数据到临时数组（避免修改原缓冲区）
        std::vector<T> temp(m_buffer.begin(), m_buffer.begin() + validSize);

        // 找到中位数的位置
        size_t mid = validSize / 2;   // 偶数窗口取下中位数
        std::nth_element(temp.begin(), temp.begin() + mid, temp.end());
        T median = temp[mid];

        // 如果是偶数窗口且需要上中位数（可选），但通常用下中位数即可
        // 如果需要精确平均值，可取消下面注释
        // if (validSize % 2 == 0) {
        //     std::nth_element(temp.begin(), temp.begin() + mid - 1, temp.end());
        //     median = (median + temp[mid-1]) / 2;
        // }

        return median;
    }

    size_t m_windowSize;        // 窗口大小
    std::vector<T> m_buffer;    // 环形缓冲区
    bool m_isFull;              // 窗口是否已满
    size_t m_index;             // 下一个要写入的位置
};

#endif // MEDIAN_FILTER_HPP
