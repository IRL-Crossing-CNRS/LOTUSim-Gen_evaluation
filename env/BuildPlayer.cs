// Batch-mode build of the Linux player of the image runs (build_player.sh).
using System.Linq;
using UnityEditor;
using UnityEditor.AddressableAssets.Settings;
using UnityEditor.Build.Reporting;
using UnityEngine;

public static class BuildPlayer
{
    public static void Build()
    {
        // The vehicles are Addressables: without this the player ships stale prefabs.
        AddressableAssetSettings.BuildPlayerContent(out var addressables);
        if (!string.IsNullOrEmpty(addressables.Error))
        {
            Debug.LogError($"[BuildPlayer] Addressables: {addressables.Error}");
            EditorApplication.Exit(1);
            return;
        }
        var scenes = EditorBuildSettings.scenes.Where(s => s.enabled).Select(s => s.path).ToArray();
        var options = new BuildPlayerOptions
        {
            scenes = scenes,
            locationPathName = System.Environment.GetEnvironmentVariable("BUILD_PLAYER_OUT"),
            target = BuildTarget.StandaloneLinux64,
            options = BuildOptions.None
        };
        BuildReport report = BuildPipeline.BuildPlayer(options);
        Debug.Log($"[BuildPlayer] {report.summary.result}, {report.summary.totalErrors} errors, {report.summary.outputPath}");
        EditorApplication.Exit(report.summary.result == BuildResult.Succeeded ? 0 : 1);
    }
}
