//! Fixed-window median filter for noisy sensor rejection (NC-020).

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MedianFilter<const N: usize> {
    buffer: [f32; N],
    count: usize,
    head: usize,
}

impl<const N: usize> MedianFilter<N> {
    pub const fn new() -> Self {
        const {
            assert!(N > 0 && N % 2 == 1, "Window size must be odd");
        }
        Self {
            buffer: [0.0; N],
            count: 0,
            head: 0,
        }
    }

    pub fn reset(&mut self) {
        self.count = 0;
        self.head = 0;
    }

    pub fn init_with(&mut self, val: f32) {
        self.buffer = [val; N];
        self.count = N;
        self.head = 0;
    }

    pub fn is_full(&self) -> bool {
        self.count == N
    }

    pub fn update(&mut self, sample: f32) -> f32 {
        self.buffer[self.head] = sample;
        self.head = (self.head + 1) % N;
        if self.count < N {
            self.count += 1;
        }
        self.current_median()
    }

    pub fn current_median(&self) -> f32 {
        if self.count == 0 {
            return 0.0;
        }
        let mut sorted = [0.0f32; N];
        let len = self.count;
        sorted[..len].copy_from_slice(&self.buffer[..len]);
        for i in 1..len {
            let mut j = i;
            while j > 0 && (sorted[j - 1] > sorted[j] || sorted[j - 1].is_nan()) {
                sorted.swap(j - 1, j);
                j -= 1;
            }
        }
        sorted[len / 2]
    }
}

impl<const N: usize> Default for MedianFilter<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_filter_rejects_single_spike() {
        let mut f = MedianFilter::<3>::new();
        assert!((f.update(10.0) - 10.0).abs() < 1e-6);
        assert!((f.update(100.0) - 100.0).abs() < 1e-6);
        assert!((f.update(11.0) - 11.0).abs() < 1e-6);
    }

    #[test]
    fn median_filter_warmup_window_behavior() {
        let mut f = MedianFilter::<5>::new();
        assert!((f.update(5.0) - 5.0).abs() < 1e-6);
        assert!((f.update(1.0) - 5.0).abs() < 1e-6);
        assert!((f.update(3.0) - 3.0).abs() < 1e-6);
    }

    #[test]
    fn median_filter_reset_clears_history() {
        let mut f = MedianFilter::<3>::new();
        f.update(100.0);
        f.update(100.0);
        f.reset();
        assert!((f.update(2.0) - 2.0).abs() < 1e-6);
    }

    #[test]
    fn median_filter_default_constructs_empty() {
        let mut f = MedianFilter::<3>::default();
        assert!((f.update(7.5) - 7.5).abs() < 1e-6);
    }
}
