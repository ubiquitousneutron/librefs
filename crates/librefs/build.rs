fn main() {
    // intel_tex_2 in kajiya-asset is C++; the plain link-lib gets
    // dropped by --as-needed before the rlibs that need it.
    println!("cargo:rustc-link-lib=stdc++");
    println!("cargo:rustc-link-arg=-Wl,--no-as-needed,-lstdc++");
}
