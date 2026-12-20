//! Serve only the bundled manifest, URDFs and their exact mesh names. No
//! request path is ever joined to a filesystem directory.
use super::Backend;
use axum::{Router, http::header, routing::get};

fn asset(bytes: &'static [u8], mime: &'static str) -> axum::routing::MethodRouter<Backend> {
    get(move || async move { ([(header::CONTENT_TYPE, mime)], bytes) })
}

pub(super) fn routes() -> Router<Backend> {
    let router = Router::new().route(
        "/models/manifest.json",
        asset(
            include_bytes!("../../../resources/models/manifest.json"),
            "application/json",
        ),
    );
    macro_rules! side {
        ($router:expr, $side:literal, $($mesh:literal),+ $(,)?) => {
            $router.route(
                concat!("/models/", $side, "/robot.urdf"),
                asset(include_bytes!(concat!("../../../resources/models/", $side, "/robot.urdf")), "application/xml"),
            )
            $(.route(
                concat!("/models/", $side, "/meshes/", $mesh),
                asset(include_bytes!(concat!("../../../resources/models/", $side, "/meshes/", $mesh)), "model/stl"),
            ))+
        };
    }
    macro_rules! arm {
        ($router:expr, $side:literal) => {
            side!(
                $router,
                $side,
                "base_link.STL",
                "Link1.STL",
                "Link2.STL",
                "Link3.STL",
                "Link4.STL",
                "Link5.STL",
                "Link6.STL",
                "Link7.STL"
            )
        };
    }
    arm!(arm!(router, "left"), "right")
}
