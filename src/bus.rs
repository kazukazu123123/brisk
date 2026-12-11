//! Host memory/device interface.

/// Error returned by host bus accesses.
///
/// The enum is `#[non_exhaustive]` so variants can be added without
/// breaking hosts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BusError {
    /// The address is unmapped or the access is not permitted.
    AccessFault,
}

/// Byte-addressed memory and device bus implemented by the host.
///
/// `size` is one of 1, 2, 4 or 8. Reads return the value zero-extended
/// to 64 bits (little-endian); writes use the low `size` bytes of `value`.
/// The core only issues naturally aligned accesses through this trait,
/// except for single-byte accesses when decomposing a misaligned
/// load/store.
pub trait Bus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError>;
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError>;

    /// Optional fast-RAM hook: return a mutable slice of guest RAM and
    /// its base guest address. When an access falls fully inside the
    /// slice the core uses it directly instead of calling
    /// [`Bus::read`]/[`Bus::write`]. The slice may be re-queried on every
    /// access, so it must be cheap to produce.
    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        None
    }
}
