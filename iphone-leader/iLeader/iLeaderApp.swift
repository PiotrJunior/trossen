import SwiftUI

@main
struct iLeaderApp: App {
    @UIApplicationDelegateAdaptor(AppDelegate.self) var appDelegate

    init() {
        UserDefaults.standard.register(defaults: [
            "ws_host": "",
            "ws_port": "50051",
            "syncLatchingEnabled": false,
            "translationUnified": true,
            "translationScale": Float(1.0),
            "translationScaleX": Float(1.0),
            "translationScaleY": Float(1.0),
            "translationScaleZ": Float(1.0),
            "rotationUnified": true,
            "rotationScale": Float(0.8),
            "rotationScaleX": Float(0.8),
            "rotationScaleY": Float(0.8),
            "rotationScaleZ": Float(0.8),
        ])
    }

    var body: some Scene {
        WindowGroup {
            NavigationStack {
                ControlPage()
            }
        }
    }
}

class AppDelegate: NSObject, UIApplicationDelegate {
    func application(_ application: UIApplication,
                     supportedInterfaceOrientationsFor window: UIWindow?)
        -> UIInterfaceOrientationMask {
        return .portrait
    }
}
