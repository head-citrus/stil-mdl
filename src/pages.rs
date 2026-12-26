const PAGE_SIZE: usize = 8;

pub struct Pages {
    indices: Vec<usize>,
}

impl Pages {
    pub fn filtered(indices: impl Iterator<Item = usize>) -> Self {
        Self {
            indices: indices.collect(),
        }
    }
    pub fn len(&self) -> usize {
        self.indices.len()
    }
    pub fn count(&self) -> usize {
        self.len().div_ceil(PAGE_SIZE).max(1)
    }
    pub fn page(&self, number: usize) -> &[usize] {
        let start = number.min(self.count() - 1) * PAGE_SIZE;
        &self.indices[start..(start + PAGE_SIZE).min(self.len())]
    }
}

#[test]
fn pages_keep_original_indices_and_clamp_after_removal() {
    let list = Pages::filtered((0..34).filter(|i| i % 2 == 1));
    assert_eq!(list.count(), 3);
    assert_eq!(list.page(1), &[17, 19, 21, 23, 25, 27, 29, 31]);
    assert_eq!(list.page(2), &[33]);
    let shorter = Pages::filtered(0..16);
    assert_eq!(shorter.count(), 2);
    assert_eq!(shorter.page(2), shorter.page(1));
    assert!(Pages::filtered(0..0).page(1).is_empty());
}
