hook.Add("PopulateContent", "STL_MDL_%ID%", function(panel, tree, node)
    local groups = %GROUPS%
    local root = node:AddNode(%CATEGORY%, "icon16/bricks.png")
    local function bind(branch, models)
        local view
        branch.DoClick = function()
            if not IsValid(view) then
                view = vgui.Create("ContentContainer", panel)
                view:SetVisible(false)
                for _, model in ipairs(models) do
                    spawnmenu.CreateContentIcon("model", view, { model = model })
                end
            end
            panel:SwitchPanel(view)
        end
    end
    local all, seen = {}, {}
    for _, group in ipairs(groups) do
        if group.name ~= "" then
            bind(root:AddNode(group.name, "icon16/folder.png"), group.models)
        end
        for _, model in ipairs(group.models) do
            if not seen[model] then
                seen[model] = true
                table.insert(all, model)
            end
        end
    end
    bind(root, all)
end)
