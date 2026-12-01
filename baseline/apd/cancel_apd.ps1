param([Parameter(Mandatory=$true)][int]$ApdProcessId)
Add-Type -AssemblyName UIAutomationClient
$processCondition = New-Object System.Windows.Automation.PropertyCondition([System.Windows.Automation.AutomationElement]::ProcessIdProperty, $ApdProcessId)
$windows = [System.Windows.Automation.AutomationElement]::RootElement.FindAll([System.Windows.TreeScope]::Children, $processCondition)
$actions = @()
foreach ($window in $windows) {
    $controls = $window.FindAll([System.Windows.Automation.TreeScope]::Descendants, [System.Windows.Automation.Condition]::TrueCondition)
    $buttons = @($controls | Where-Object {
        $_.Current.ControlType -eq [System.Windows.Automation.ControlType]::Button -and
        $_.Current.IsEnabled -and -not $_.Current.IsOffscreen -and
        $_.Current.Name -match '^(Cancel|Stop|Abort|Interrupt)$'
    })
    if ($buttons.Count -gt 0) {
        $button = $buttons[0]
        ([System.Windows.Automation.InvokePattern]$button.GetCurrentPattern([System.Windows.Automation.InvokePattern]::Pattern)).Invoke()
        $actions += $button.Current.Name
        break
    }
}
@{pid=$ApdProcessId; invoked=$actions} | ConvertTo-Json -Compress
