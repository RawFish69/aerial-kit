# Configurator branding

The app uses the [app icon](../public/brand/aerial-kit-icon.svg), a white rocket-style drone with four cyan rotors on navy `#10316e`, at 32 px in the header. The favicon and the 16 to 20 px places use the [small version](../public/brand/aerial-kit-icon-small.svg). The displayed name is **Aerial Kit**, with a space.

The header asset uses `import.meta.env.BASE_URL`; Vite rewrites the favicon URL for the build base. This keeps both working when the app is served at a subpath.

See the repository [brand guide](../../../docs/branding.md).
