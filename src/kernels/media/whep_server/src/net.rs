//! Local host IPv4 discovery for WebRTC ICE host candidates.

use std::net::{IpAddr, Ipv4Addr, UdpSocket};

/// Discover bindable local IPv4 addresses for ICE host candidates.
///
/// Non-loopback LAN addresses come first so browsers on LAN connect without
/// STUN; `127.0.0.1` is included for SSH tunnel / local development flows.
pub fn discover_bind_ips(explicit: &[String]) -> Vec<IpAddr> {
    let mut ips: Vec<IpAddr> = Vec::new();

    for raw in explicit {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Ok(ip) = trimmed.parse::<IpAddr>() {
            push_unique(&mut ips, ip);
        }
    }
    if !ips.is_empty() {
        return ips;
    }

    for ip in platform_ipv4_addrs() {
        push_unique(&mut ips, IpAddr::V4(ip));
    }

    if let Ok(probe) = UdpSocket::bind("0.0.0.0:0") {
        if probe.connect("8.8.8.8:80").is_ok() {
            if let Ok(local) = probe.local_addr() {
                let ip = local.ip();
                if !ip.is_unspecified() && !ip.is_loopback() {
                    push_unique(&mut ips, ip);
                }
            }
        }
    }

    push_unique(&mut ips, IpAddr::V4(Ipv4Addr::LOCALHOST));
    ips
}

fn push_unique(out: &mut Vec<IpAddr>, ip: IpAddr) {
    if !out.contains(&ip) {
        out.push(ip);
    }
}

#[cfg(unix)]
fn platform_ipv4_addrs() -> Vec<Ipv4Addr> {
    use std::ptr;

    let mut out = Vec::new();
    let mut ifap: *mut libc::ifaddrs = ptr::null_mut();
    unsafe {
        if libc::getifaddrs(&mut ifap) != 0 || ifap.is_null() {
            return out;
        }
        let mut cur = ifap;
        while !cur.is_null() {
            let ifa = &*cur;
            let flags = ifa.ifa_flags as i32;
            let is_up = (flags & libc::IFF_UP) != 0;
            if is_up && !ifa.ifa_addr.is_null() && (*ifa.ifa_addr).sa_family as i32 == libc::AF_INET
            {
                let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                let addr = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
                if !addr.is_unspecified() && !addr.is_link_local() && !addr.is_loopback() {
                    if !out.contains(&addr) {
                        out.push(addr);
                    }
                }
            }
            cur = ifa.ifa_next;
        }
        libc::freeifaddrs(ifap);
    }
    out
}

#[cfg(not(unix))]
fn platform_ipv4_addrs() -> Vec<Ipv4Addr> {
    Vec::new()
}
